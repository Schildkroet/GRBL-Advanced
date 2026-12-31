/*
  MotionControl.c - high level interface for issuing motion commands
  Part of Grbl-Advanced

  Copyright (c) 2011-2016 Sungeun K. Jeon for Gnea Research LLC
  Copyright (c) 2009-2011 Simen Svale Skogsrud
  Copyright (c) 2017-2024 Patrick F.

  Grbl-Advanced is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  Grbl-Advanced is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with Grbl-Advanced.  If not, see <http://www.gnu.org/licenses/>.
*/
#include <string.h>
#include "Settings.h"
#include "System.h"
#include "Config.h"
#include "GCode.h"
#include "Probe.h"
#include "Limits.h"
#include "System32.h"
#include "Protocol.h"
#include "SpindleControl.h"
#include "Stepper.h"
#include "Report.h"
#include "CoolantControl.h"
#include "MotionControl.h"
#include "defaults.h"
#include "PID.h"
#include "Encoder.h"
#include "Print.h"


// Backlash compensation
// The lash state of an axis is the position [steps] inside its backlash window:
//   0 = seated by a negative move, backlash_total = seated by a positive move.
// A positive move needs (total - state) correction steps, a negative move needs (state) steps.
// NOTE: backlash_state is ahead of the machine, it includes all queued motions. The stepper module
// tracks the executed state, which is used to resync after queued motions have been discarded.
// NOTE: Everything is calculated per motor. On CoreXY machines X and Y are the motors A and B, because
// the backlash is located in the drives: $140 = Motor A, $141 = Motor B.
static float target_prev[N_AXIS] = {0.0};
static float motor_prev[N_AXIS] = {0.0};        // Motor position [mm], where direction was determined last
static int32_t backlash_total[N_AXIS];
static int32_t backlash_state[N_AXIS];
static int8_t backlash_dir[N_AXIS];             // Direction of last move. Seeds state, if backlash gets enabled
static uint8_t backlash_init = 0;
static uint8_t backlash_sync_cnt = 0;           // Incremented on each resync

// Sync move
static int32_t pos_z = 0;
static volatile uint8_t wait_spindle = 0;
static uint8_t start_sync = 0;
static uint16_t enc_cnt_prev = 0;
static uint32_t EncValue = 0;
static float sync_pitch = 0.0;

static float in = 0.0, out = 0.0, set = 0.0;
static PID_t pid;


// Backlash of axis in steps. 0 if compensation is disabled.
static int32_t MC_GetBacklashSteps(uint8_t axis)
{
    if(BIT_IS_FALSE(settings.flags_ext, BITFLAG_ENABLE_BACKLASH_COMP) || settings.backlash[axis] < 0.0001f)
    {
        return 0;
    }

    return lroundf(settings.backlash[axis] * settings.steps_per_mm[axis]);
}


// Position of motor [mm] for given axis position
static float MC_GetMotorPosition(const float *pos, uint8_t motor)
{
#ifdef COREXY
    if(motor == A_MOTOR)
    {
        return pos[X_AXIS] + pos[Y_AXIS];
    }
    else if(motor == B_MOTOR)
    {
        return pos[X_AXIS] - pos[Y_AXIS];
    }
#endif

    return pos[motor];
}


// Position of motor in steps for given axis position. Must be rounded the same way as in the planner.
static int32_t MC_GetMotorSteps(const float *pos, uint8_t motor)
{
#ifdef COREXY
    if(motor == A_MOTOR || motor == B_MOTOR)
    {
        int32_t x = lroundf(pos[X_AXIS] * settings.steps_per_mm[X_AXIS]);
        int32_t y = lroundf(pos[Y_AXIS] * settings.steps_per_mm[Y_AXIS]);

        return (motor == A_MOTOR) ? (x + y) : (x - y);
    }
#endif

    return lroundf(pos[motor] * settings.steps_per_mm[motor]);
}


// Get end position of a part of a move
static void MC_GetPartTarget(const float *start, const float *target, float frac, float *part)
{
    for(uint8_t i = 0; i < N_AXIS; i++)
    {
        part[i] = (frac < 1.0f) ? (start[i] + (target[i] - start[i]) * frac) : target[i];
    }
}


// Take over changed settings. Settings can only be changed while no motion is queued.
static void MC_UpdateBacklashSettings(void)
{
    for(uint8_t i = 0; i < N_AXIS; i++)
    {
        int32_t total = MC_GetBacklashSteps(i);

        if(total != backlash_total[i])
        {
            if(backlash_total[i] == 0)
            {
                backlash_state[i] = (backlash_dir[i] > 0) ? total : 0;
            }
            else if(backlash_state[i] == backlash_total[i] || backlash_state[i] > total)
            {
                // Keep axis seated on positive side
                backlash_state[i] = total;
            }

            backlash_total[i] = total;
            Stepper_SetBacklashState(i, backlash_state[i]);
        }
    }
}


void MC_Init(void)
{
    if(backlash_init == 0)
    {
        // Real state is unknown after power-up. Assume same state as after homing.
        MC_SetBacklashHomed((1 << N_AXIS) - 1);
        backlash_init = 1;
    }

    // Lash state is kept on a soft reset, because the axes didn't move
    MC_SyncBacklashPosition();

    PID_Create(&pid, &in, &out, &set, 1.8, 22, 0.08);
    PID_Limits(&pid, -0.7, 0.7);
    PID_EnableAuto(&pid);

    pos_z = 0;
    wait_spindle = 0;
    start_sync = 0;
    enc_cnt_prev = 0;
    sync_pitch = 0;
    EncValue = 0;
}


// Sync to the executed position and lash state. Must be called after queued motions were discarded.
void MC_SyncBacklashPosition(void)
{
    // Update target_prev
    System_ConvertArraySteps2Mpos(target_prev, sys_position);

    for(uint8_t i = 0; i < N_AXIS; i++)
    {
        motor_prev[i] = MC_GetMotorPosition(target_prev, i);
        backlash_state[i] = Stepper_GetBacklashState(i);
    }

    backlash_sync_cnt++;
}


// Set lash state of homed axes. Homing always ends with the pull-off motion away from the switch.
void MC_SetBacklashHomed(uint8_t cycle_mask)
{
    float pull_off[N_AXIS];

    for(uint8_t i = 0; i < N_AXIS; i++)
    {
        pull_off[i] = 0.0f;

        if(BIT_IS_TRUE(cycle_mask, BIT(i)))
        {
            // Homing in negative direction -> pull-off in positive direction
            pull_off[i] = BIT_IS_TRUE(settings.homing_dir_mask, BIT(i)) ? 1.0f : -1.0f;
        }
    }

    for(uint8_t i = 0; i < N_AXIS; i++)
    {
        float dir = MC_GetMotorPosition(pull_off, i);

        // Motors which didn't move keep their state
        if(dir != 0.0f)
        {
            backlash_total[i] = MC_GetBacklashSteps(i);
            backlash_state[i] = (dir > 0.0f) ? backlash_total[i] : 0;
            backlash_dir[i] = (dir > 0.0f) ? 1 : -1;
            Stepper_SetBacklashState(i, backlash_state[i]);
        }
    }
}


void MC_WaitPlannerFree(void)
{
    // If the buffer is full: good! That means we are well ahead of the robot.
    // Remain in this loop until there is room in the buffer.
    do
    {
        Protocol_ExecuteRealtime(); // Check for any run-time commands

        if(sys.abort)
        {
            // Bail, if system abort.
            return;
        }

        if(Planner_CheckBufferFull())
        {
            // Auto-cycle start when buffer is full.
            Protocol_AutoCycleStart();
        }
        else
        {
            break;
        }
    } while(1);
}


// Execute linear motion in absolute millimeter coordinates. Feed rate given in millimeters/second
// unless invert_feed_rate is true. Then the feed_rate means that the motion should be completed in
// (1 minute)/feed_rate time.
// NOTE: This is the primary gateway to the grbl planner. All line motions, including arc line
// segments, must pass through this routine before being passed to the planner. The seperation of
// mc_line and plan_buffer_line is done primarily to place non-planner-type functions from being
// in the planner and to let backlash compensation or canned cycle integration simple and direct.
void MC_Line(const float *target, const Planner_LineData_t *pl_data)
{
    Planner_LineData_t pl_data_new;

    memcpy(&pl_data_new, pl_data, sizeof(Planner_LineData_t));

    // If enabled, check for soft limit violations. Placed here all line motions are picked up
    // from everywhere in Grbl.
    if(BIT_IS_TRUE(settings.flags, BITFLAG_SOFT_LIMIT_ENABLE))
    {
        // NOTE: Block jog state. Jogging is a special case and soft limits are handled independently.
        if(sys.state != STATE_JOG)
        {
            Limits_SoftCheck(target);
        }
    }

    // If in check gcode mode, prevent motion by blocking planner. Soft limits still work.
    if(sys.state == STATE_CHECK_MODE)
    {
        return;
    }

    // NOTE: Backlash compensation may be installed here. It will need direction info to track when
    // to insert a backlash line motion(s) before the intended line motion and will require its own
    // plan_check_full_buffer() and check for system abort loop. Also for position reporting
    // backlash steps will need to be also tracked, which will need to be kept at a system level.
    // There are likely some other things that will need to be tracked as well. However, we feel
    // that backlash compensation should NOT be handled by Grbl itself, because there are a myriad
    // of ways to implement it and can be effective or ineffective for different CNC machines. This
    // would be better handled by the interface as a post-processor task, where the original g-code
    // is translated and inserts backlash motions that best suits the machine.
    // NOTE: Perhaps as a middle-ground, all that needs to be sent is a flag or special command that
    // indicates to Grbl what is a backlash compensation motion, so that Grbl executes the move but
    // doesn't update the machine position values. Since the position values used by the g-code
    // parser and planner are separate from the system machine positions, this is doable.

    MC_WaitPlannerFree();
    if(sys.abort)
    {
        return;
    }

    MC_UpdateBacklashSettings();

    uint8_t ret = PLAN_EMPTY_BLOCK;
    float start[N_AXIS];
    int8_t dir[N_AXIS];
    int32_t max_correction = 0;
    float seg_len = 0.0f;

    memcpy(start, target_prev, sizeof(start));

    // Determine direction and outstanding correction of each motor
    for(uint8_t i = 0; i < N_AXIS; i++)
    {
        // Very small moves (float noise) are summed up, because motor_prev is not updated.
        float motor = MC_GetMotorPosition(target, i);
        float delta = motor - motor_prev[i];

        dir[i] = 0;

        if(fabsf(delta) > BACKLASH_MIN_MOVE_MM)
        {
            dir[i] = (delta > 0.0f) ? 1 : -1;
        }

#ifndef COREXY
        // Every real step counts. Not on CoreXY, where steps may jitter due to rounding of X and Y.
        int32_t delta_steps = MC_GetMotorSteps(target, i) - MC_GetMotorSteps(start, i);

        if(delta_steps != 0)
        {
            dir[i] = (delta_steps > 0) ? 1 : -1;
        }
#endif

        if(dir[i] != 0)
        {
            backlash_dir[i] = dir[i];
            motor_prev[i] = motor;

            int32_t correction = (dir[i] > 0) ? (backlash_total[i] - backlash_state[i]) : backlash_state[i];
            max_correction = max(max_correction, correction);
        }

        seg_len += (target[i] - start[i]) * (target[i] - start[i]);
    }
    seg_len = sqrtf(seg_len);

    // Spread correction over the start of the move, as far as its length allows. The complete correction
    // is always done within this move, otherwise the axis would be off for the following moves.
    uint8_t n_calls = 1;
    while(n_calls < BACKLASH_CORRECTION_SEGMENTS && n_calls < max_correction &&
          seg_len >= (float)(n_calls + 1) * BACKLASH_SPLIT_SEGMENT_MM)
    {
        n_calls++;
    }

    float frac[BACKLASH_CORRECTION_SEGMENTS];
    float part_target[N_AXIS];
    uint8_t usable[BACKLASH_CORRECTION_SEGMENTS] = {0};  // Bitmask of motors, which can be corrected in this part
    uint8_t usable_cnt[N_AXIS] = {0};
    int32_t steps_prev[N_AXIS];

    for(uint8_t i = 0; i < N_AXIS; i++)
    {
        steps_prev[i] = MC_GetMotorSteps(start, i);
    }

    // Correction must have the same direction as the steps of the part. Only CoreXY can have parts with
    // a single step in opposite direction due to rounding.
    for(uint8_t call_idx = 0; call_idx < n_calls; call_idx++)
    {
        frac[call_idx] = (call_idx < n_calls - 1) ? ((float)(call_idx + 1) * BACKLASH_SPLIT_SEGMENT_MM / seg_len) : 1.0f;
        MC_GetPartTarget(start, target, frac[call_idx], part_target);

        for(uint8_t i = 0; i < N_AXIS; i++)
        {
            int32_t steps = MC_GetMotorSteps(part_target, i);

            if(dir[i] != 0 && (steps - steps_prev[i]) * dir[i] >= 0)
            {
                usable[call_idx] |= BIT(i);
                usable_cnt[i]++;
            }
            steps_prev[i] = steps;
        }
    }

    uint8_t sync_cnt = backlash_sync_cnt;

    for(uint8_t call_idx = 0; call_idx < n_calls; call_idx++)
    {
        if(call_idx > 0)
        {
            MC_WaitPlannerFree();

            // Drop remaining part, if the queue was flushed while waiting (e.g. jog cancel)
            if(sys.abort || sync_cnt != backlash_sync_cnt)
            {
                return;
            }
        }

        MC_GetPartTarget(start, target, frac[call_idx], part_target);

        if(pl_data->condition & PL_COND_FLAG_INVERSE_TIME)
        {
            // Inverse time applies to the complete move. Scale to this part.
            pl_data_new.feed_rate = pl_data->feed_rate / (frac[call_idx] - ((call_idx > 0) ? frac[call_idx - 1] : 0.0f));
        }

        for(uint8_t i = 0; i < N_AXIS; i++)
        {
            int32_t correction = 0;

            if(BIT_IS_TRUE(usable[call_idx], BIT(i)))
            {
                // Last usable part always gets everything that is left
                correction = (dir[i] > 0) ? (backlash_total[i] - backlash_state[i]) : backlash_state[i];
                correction /= usable_cnt[i];
                correction *= dir[i];
                usable_cnt[i]--;
            }

            backlash_state[i] += correction;
            pl_data_new.backlash_steps[i] = correction;
        }

        ret = Planner_BufferLine(part_target, &pl_data_new);
        memcpy(target_prev, part_target, sizeof(target_prev));
    }

    // Plan and queue motion into planner buffer
    if (ret == PLAN_EMPTY_BLOCK)
    {
        if(BIT_IS_TRUE(settings.flags, BITFLAG_LASER_MODE))
        {
            // Correctly set spindle state, if there is a coincident position passed. Forces a buffer
            // sync while in M3 laser mode only.
            if (pl_data_new.condition & PL_COND_FLAG_SPINDLE_CW)
            {
                Spindle_Sync(PL_COND_FLAG_SPINDLE_CW, pl_data_new.spindle_speed);
            }
        }
    }
}


void MC_LineSync(const float *target, const Planner_LineData_t *pl_data, float pitch)
{
    uint8_t old_f_override = sys.f_override;

    // Put in hold state -  no moves will be started
    sys.state = STATE_HOLD;

    sync_pitch = pitch;

    PID_Tune(&pid, 20, 130.0, 0.0);

    // Disable feed override
    sys.f_override = DEFAULT_FEED_OVERRIDE;
    sys.report_ovr_counter = 0; // Set to report change immediately

    Planner_UpdateVelocityProfileParams();
    Planner_CycleReinitialize();

    // Save current z position
    pos_z = sys_position[Z_AXIS];

    // Calculate mm/s
    float feed = pl_data->feed_rate / 60.0;

    // Calculate distance [mm] which is needed for acceleration; ToDo: Include x-axis
    float s_d = ((feed * feed) / ((settings.acceleration[Z_AXIS] / 3600) * 2));
    // Increase it by a small amount
    s_d += 0.05;

    // Calculate position, when feedrate is reached
    pos_z -= (int32_t)(s_d * settings.steps_per_mm[Z_AXIS]);

    MC_Line(target, pl_data);
    sys.sync_move = 1;

    // Clear
    Encoder_Zero();

    // Wait for spindle sync
    while(!Encoder_Zero())
    {
        Protocol_ExecuteRealtime(); // Check for any run-time commands

        if(sys.abort)
        {
            // Bail, if system abort.
            return;
        }
    }

    // Set state back to idle - queued move will be started
    sys.state = STATE_IDLE;

    // Trigger immediate start of cycle
    Protocol_AutoCycleStart();
    Protocol_ExecRtSystem();

    // Wait till sync move is finished
    Protocol_BufferSynchronize();
    sys.sync_move = 0;
    start_sync = 0;
    wait_spindle = 0;
    Stepper_Ovr(0.0);

    // Restore old override
    sys.f_override = old_f_override;
    sys.report_ovr_counter = 0; // Set to report change immediately

    Planner_UpdateVelocityProfileParams();
    Planner_CycleReinitialize();
}


void MC_LineSyncStart(void)
{
    wait_spindle = 1;
}


void MC_UpdateSyncMove(void)
{
    if(sys.sync_move)
    {
        if(start_sync == 0)
        {
            if(sys_position[Z_AXIS] <= pos_z)
            {
                // Start sync
                start_sync = 1;

                in = 0.0;
                PID_Compute(&pid);

                // Save sys position at start
                pos_z = sys_position[Z_AXIS];
                // Reset encoder value
                EncValue = 0;
                enc_cnt_prev = (uint16_t)Encoder_GetValue();
            }
        }
        else
        {
            uint16_t cnt = (uint16_t)Encoder_GetValue();
            uint32_t cnt_diff = 0;

            // Calculate ticks since last event
            if(cnt < enc_cnt_prev)
            {
                // Ovf
                cnt_diff = (0xFFFF - enc_cnt_prev) + cnt;
            }
            else
            {
                cnt_diff = cnt - enc_cnt_prev;
            }
            enc_cnt_prev = cnt;
            EncValue += cnt_diff;

            // Calculate revolutions since start
            float rev_actual = (float)EncValue / settings.enc_ppr;
            // Distance since start
            float dist_expected = rev_actual * sync_pitch;

            // Expected distance since start
            float dist_act = ((sys_position[Z_AXIS] - pos_z) / settings.steps_per_mm[Z_AXIS]) * -1.0;

            // Error
            in = dist_expected - dist_act;

            // Compute
            PID_Compute(&pid);

            // Apply
            Stepper_Ovr(out);
        }
    }
}


// Execute an arc in offset mode format. position == current xyz, target == target xyz,
// offset == offset from current xyz, axis_X defines circle plane in tool space, axis_linear is
// the direction of helical travel, radius == circle radius, isclockwise boolean. Used
// for vector transformation direction.
// The arc is approximated by generating a huge number of tiny, linear segments. The chordal tolerance
// of each segment is configured in settings.arc_tolerance, which is defined to be the maximum normal
// distance from segment to the circle when the end points both lie on the circle.
void MC_Arc(const float *target,
            Planner_LineData_t *pl_data,
            float *position,
            const float *offset,
            float radius,
            uint8_t axis_0,
            uint8_t axis_1,
            uint8_t axis_linear,
            uint8_t is_clockwise_arc)
{
    float center_axis0 = position[axis_0] + offset[axis_0];
    float center_axis1 = position[axis_1] + offset[axis_1];
    float r_axis0 = -offset[axis_0];  // Radius vector from center to current location
    float r_axis1 = -offset[axis_1];
    float rt_axis0 = target[axis_0] - center_axis0;
    float rt_axis1 = target[axis_1] - center_axis1;

    // CCW angle between position and target from circle center. Only one atan2() trig computation required.
    float angular_travel = atan2(r_axis0*rt_axis1-r_axis1*rt_axis0, r_axis0*rt_axis0+r_axis1*rt_axis1);
    if(is_clockwise_arc)   // Correct atan2 output per direction
    {
        if(angular_travel >= -ARC_ANGULAR_TRAVEL_EPSILON)
        {
            angular_travel -= 2*M_PI;
        }
    }
    else
    {
        if(angular_travel <= ARC_ANGULAR_TRAVEL_EPSILON)
        {
            angular_travel += 2*M_PI;
        }
    }

    // NOTE: Segment end points are on the arc, which can lead to the arc diameter being smaller by up to
    // (2x) settings.arc_tolerance. For 99% of users, this is just fine. If a different arc segment fit
    // is desired, i.e. least-squares, midpoint on arc, just change the mm_per_arc_segment calculation.
    // For the intended uses of Grbl, this value shouldn't exceed 2000 for the strictest of cases.
    radius += settings.arc_tolerance;
    uint16_t segments = floor(fabs(0.5*angular_travel*radius) / sqrt(settings.arc_tolerance*(2*radius - settings.arc_tolerance)));
    if(segments)
    {
        // Multiply inverse feed_rate to compensate for the fact that this movement is approximated
        // by a number of discrete segments. The inverse feed_rate should be correct for the sum of
        // all segments.
        if (pl_data->condition & PL_COND_FLAG_INVERSE_TIME)
        {
            pl_data->feed_rate *= segments;
            BIT_FALSE(pl_data->condition, PL_COND_FLAG_INVERSE_TIME); // Force as feed absolute mode over arc segments.
        }

        float theta_per_segment = angular_travel / segments;
        float linear_per_segment = (target[axis_linear] - position[axis_linear])/segments;

        /* Vector rotation by transformation matrix: r is the original vector, r_T is the rotated vector,
        and phi is the angle of rotation. Solution approach by Jens Geisler.
            r_T = [cos(phi) -sin(phi);
                    sin(phi)  cos(phi] * r ;

        For arc generation, the center of the circle is the axis of rotation and the radius vector is
        defined from the circle center to the initial position. Each line segment is formed by successive
        vector rotations. Single precision values can accumulate error greater than tool precision in rare
        cases. So, exact arc path correction is implemented. This approach avoids the problem of too many very
        expensive trig operations [sin(),cos(),tan()] which can take 100-200 usec each to compute.

        Small angle approximation may be used to reduce computation overhead further. A third-order approximation
        (second order sin() has too much error) holds for most, if not, all CNC applications. Note that this
        approximation will begin to accumulate a numerical drift error when theta_per_segment is greater than
        ~0.25 rad(14 deg) AND the approximation is successively used without correction several dozen times. This
        scenario is extremely unlikely, since segment lengths and theta_per_segment are automatically generated
        and scaled by the arc tolerance setting. Only a very large arc tolerance setting, unrealistic for CNC
        applications, would cause this numerical drift error. However, it is best to set N_ARC_CORRECTION from a
        low of ~4 to a high of ~20 or so to avoid trig operations while keeping arc generation accurate.

        This approximation also allows mc_arc to immediately insert a line segment into the planner
        without the initial overhead of computing cos() or sin(). By the time the arc needs to be applied
        a correction, the planner should have caught up to the lag caused by the initial mc_arc overhead.
        This is important when there are successive arc motions.
        */
        // Computes: cos_T = 1 - theta_per_segment^2/2, sin_T = theta_per_segment - theta_per_segment^3/6) in ~52usec
        float cos_T = 2.0 - theta_per_segment*theta_per_segment;
        float sin_T = theta_per_segment*0.16666667*(cos_T + 4.0);
        cos_T *= 0.5;

        float sin_Ti;
        float cos_Ti;
        float r_axisi;
        uint8_t count = 0;

        for (uint16_t i = 1; i < segments; i++) // Increment (segments-1).
        {
            if(count < N_ARC_CORRECTION)
            {
                // Apply vector rotation matrix. ~180 nsec
                r_axisi = r_axis0*sin_T + r_axis1*cos_T;
                r_axis0 = r_axis0*cos_T - r_axis1*sin_T;
                r_axis1 = r_axisi;
                count++;
            }
            else
            {
                // Arc correction to radius vector. Computed only every N_ARC_CORRECTION increments. ~37 usec
                // Compute exact location by applying transformation matrix from initial radius vector(=-offset).
                cos_Ti = cos(i*theta_per_segment);
                sin_Ti = sin(i*theta_per_segment);
                r_axis0 = -offset[axis_0]*cos_Ti + offset[axis_1]*sin_Ti;
                r_axis1 = -offset[axis_0]*sin_Ti - offset[axis_1]*cos_Ti;
                count = 0;
            }

            // Update arc_target location
            position[axis_0] = center_axis0 + r_axis0;
            position[axis_1] = center_axis1 + r_axis1;
            position[axis_linear] += linear_per_segment;

            MC_Line(position, pl_data);

            // Bail mid-circle on system abort. Runtime command check already performed by mc_line.
            if(sys.abort)
            {
                return;
            }
        }
    }

    // Ensure last segment arrives at target location.
    MC_Line(target, pl_data);
}


// Execute dwell in seconds.
void MC_Dwell(float seconds)
{
    if(sys.state == STATE_CHECK_MODE)
    {
        return;
    }

    // TODO: DWELL sys.state
    Protocol_BufferSynchronize();
    Delay_sec(seconds, DELAY_MODE_DWELL);
}


// Perform homing cycle to locate and set machine zero. Only '$H' executes this command.
// NOTE: There should be no motions in the buffer and Grbl must be in an idle state before
// executing the homing cycle. This prevents incorrect buffered plans after homing.
void MC_HomigCycle(uint8_t cycle_mask)
{
    Stepper_WakeUp();

    // Check and abort homing cycle, if hard limits are already enabled. Helps prevent problems
    // with machines with limits wired on both ends of travel to one limit pin.
    // TODO: Move the pin-specific LIMIT_PIN call to limits.c as a function.
#ifdef LIMITS_TWO_SWITCHES_ON_AXES
    if(Limits_GetState())
    {
        MC_Reset(); // Issue system reset and ensure spindle and coolant are shutdown.
        System_SetExecAlarm(EXEC_ALARM_HARD_LIMIT);

        return;
    }
#endif

    Limits_Disable(); // Disable hard limits pin change register for cycle duration

    // -------------------------------------------------------------------------------------
    // Perform homing routine. NOTE: Special motion case. Only system reset works.

#ifdef HOMING_SINGLE_AXIS_COMMANDS
    if(cycle_mask)
    {
        // Perform homing cycle based on mask.
        Limits_GoHome(cycle_mask);
    }
    else
#endif
    {
        (void)cycle_mask;
        // Search to engage all axes limit switches at faster homing seek rate.
        Limits_GoHome(HOMING_CYCLE_0);  // Homing cycle 0
#ifdef HOMING_CYCLE_1
        Limits_GoHome(HOMING_CYCLE_1);  // Homing cycle 1
#endif

#ifdef HOMING_CYCLE_2
        Limits_GoHome(HOMING_CYCLE_2);  // Homing cycle 2
#endif
    }

    Protocol_ExecuteRealtime(); // Check for reset and set system abort.
    if(sys.abort)
    {
        // Did not complete. Alarm state set by mc_alarm.
        return;
    }

    // Homing cycle complete! Setup system for normal operation.
    // -------------------------------------------------------------------------------------

    // Sync gcode parser and planner positions to homed position.
    GC_SyncPosition();
    Planner_SyncPosition();

    // If hard limits feature enabled, re-enable hard limits pin change register after homing cycle.
    Limits_Init();
}


// Perform tool length probe cycle. Requires probe switch.
// NOTE: Upon probe failure, the program will be stopped and placed into ALARM state.
uint8_t MC_ProbeCycle(const float *target, const Planner_LineData_t *pl_data, uint8_t parser_flags)
{
    // TODO: Need to update this cycle so it obeys a non-auto cycle start.
    if(sys.state == STATE_CHECK_MODE)
    {
        return GC_PROBE_CHECK_MODE;
    }

    // Finish all queued commands and empty planner buffer before starting probe cycle.
    Protocol_BufferSynchronize();
    if(sys.abort)
    {
        // Return if system reset has been issued.
        return GC_PROBE_ABORT;
    }

    // Initialize probing control variables
    uint8_t is_probe_away = BIT_IS_TRUE(parser_flags,GC_PARSER_PROBE_IS_AWAY);
    uint8_t is_no_error = BIT_IS_TRUE(parser_flags,GC_PARSER_PROBE_IS_NO_ERROR);

    sys.probe_succeeded = false; // Re-initialize probe history before beginning cycle.
    Probe_ConfigureInvertMask(is_probe_away);

    // After syncing, check if probe is already triggered. If so, halt and issue alarm.
    // NOTE: This probe initialization error applies to all probing cycles.
    if(Probe_GetState())   // Check probe pin state.
    {
        System_SetExecAlarm(EXEC_ALARM_PROBE_FAIL_INITIAL);
        Protocol_ExecuteRealtime();
        Probe_ConfigureInvertMask(false); // Re-initialize invert mask before returning.

        return GC_PROBE_FAIL_INIT; // Nothing else to do but bail.
    }

    // Setup and queue probing motion. Auto cycle-start should not start the cycle.
    MC_Line(target, pl_data);

    // Activate the probing state monitor in the stepper module.
    sys_probe_state = PROBE_ACTIVE;

    // Perform probing cycle. Wait here until probe is triggered or motion completes.
    System_SetExecStateFlag(EXEC_CYCLE_START);
    do
    {
        Protocol_ExecuteRealtime();

        if(sys.abort)
        {
            // Check for system abort
            return(GC_PROBE_ABORT);
        }
    } while(sys.state != STATE_IDLE);

    // Probing cycle complete!

    // Set state variables and error out, if the probe failed and cycle with error is enabled.
    if(sys_probe_state == PROBE_ACTIVE)
    {
        if(is_no_error)
        {
            memcpy(sys_probe_position, (const void *)sys_position, sizeof(sys_position));
        }
        else
        {
            System_SetExecAlarm(EXEC_ALARM_PROBE_FAIL_CONTACT);
        }
    }
    else
    {
        sys.probe_succeeded = true; // Indicate to system the probing cycle completed successfully.
    }

    sys_probe_state = PROBE_OFF; // Ensure probe state monitor is disabled.
    Probe_ConfigureInvertMask(false); // Re-initialize invert mask.
    Protocol_ExecuteRealtime();   // Check and execute run-time commands

    // Reset the stepper and planner buffers to remove the remainder of the probe motion.
    Stepper_Reset(); // Reset step segment buffer.
    Planner_Reset(); // Reset planner buffer. Zero planner positions. Ensure probing motion is cleared.
    Planner_SyncPosition(); // Sync planner position to current machine position.
    MC_SyncBacklashPosition();

#ifdef MESSAGE_PROBE_COORDINATES
    // All done! Output the probe position as message.
    Report_ProbeParams();
#endif

    if(sys.probe_succeeded)
    {
        // Successful probe cycle.
        return GC_PROBE_FOUND;
    }
    else
    {
        // Failed to trigger probe within travel. With or without error.
        return GC_PROBE_FAIL_END;
    }
}


#ifdef ENABLE_PARKING_OVERRIDE_CONTROL
void MC_OverrideCtrlUpdate(uint8_t override_state)
{
    // Finish all queued commands before altering override control state
    Protocol_BufferSynchronize();

    if(sys.abort)
    {
        return;
    }

    sys.override_ctrl = override_state;
}
#endif


// Plans and executes the single special motion case for parking. Independent of main planner buffer.
// NOTE: Uses the always free planner ring buffer head to store motion parameters for execution.
#ifdef PARKING_ENABLE
void MC_ParkingMotion(const float *parking_target, const Planner_LineData_t *pl_data)
{
    if(sys.abort)
    {
        // Block during abort.
        return;
    }

    uint8_t plan_status = Planner_BufferLine(parking_target, pl_data);

    if(plan_status)
    {
        BIT_TRUE(sys.step_control, STEP_CONTROL_EXECUTE_SYS_MOTION);
        BIT_FALSE(sys.step_control, STEP_CONTROL_END_MOTION); // Allow parking motion to execute, if feed hold is active.
        Stepper_ParkingSetupBuffer(); // Setup step segment buffer for special parking motion case
        Stepper_PrepareBuffer();
        Stepper_WakeUp();

        do
        {
            Protocol_ExecRtSystem();

            if(sys.abort)
            {
                return;
            }
        }
        while (sys.step_control & STEP_CONTROL_EXECUTE_SYS_MOTION);

        Stepper_ParkingRestoreBuffer(); // Restore step segment buffer to normal run state.
    }
    else
    {
        BIT_FALSE(sys.step_control, STEP_CONTROL_EXECUTE_SYS_MOTION);
        Protocol_ExecRtSystem();
    }

}
#endif


// Method to ready the system to reset by setting the realtime reset command and killing any
// active processes in the system. This also checks if a system reset is issued while Grbl
// is in a motion state. If so, kills the steppers and sets the system alarm to flag position
// lost, since there was an abrupt uncontrolled deceleration. Called at an interrupt level by
// realtime abort command and hard limits. So, keep to a minimum.
void MC_Reset(void)
{
    // Only this function can set the system reset. Helps prevent multiple kill calls.
    if(BIT_IS_FALSE(sys_rt_exec_state, EXEC_RESET))
    {
        System_SetExecStateFlag(EXEC_RESET);

        // Kill spindle and coolant.
        Spindle_Stop();
        Coolant_Stop();
        Limits_Disable();

        // Kill steppers only if in any motion state, i.e. cycle, actively holding, or homing.
        // NOTE: If steppers are kept enabled via the step idle delay setting, this also keeps
        // the steppers enabled by avoiding the go_idle call altogether, unless the motion state is
        // violated, by which, all bets are off.
        if ((sys.state & (STATE_CYCLE | STATE_HOMING | STATE_JOG)) || (sys.step_control & (STEP_CONTROL_EXECUTE_HOLD | STEP_CONTROL_EXECUTE_SYS_MOTION)))
        {
            if(sys.state == STATE_HOMING)
            {
                if(!sys_rt_exec_alarm)
                {
                    System_SetExecAlarm(EXEC_ALARM_HOMING_FAIL_RESET);
                }
            }
            else
            {
                System_SetExecAlarm(EXEC_ALARM_ABORT_CYCLE);
            }

            Stepper_Disable(0); // Force kill steppers. Position has likely been lost.
        }
    }
}
