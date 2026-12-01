/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "AP_Periph.h"

#if AP_PERIPH_WAND_ENABLED

#ifndef AP_PERIPH_WAND_PAN_IN_DEFAULT
#define AP_PERIPH_WAND_PAN_IN_DEFAULT 11
#endif

#ifndef AP_PERIPH_WAND_TILT_IN_DEFAULT
#define AP_PERIPH_WAND_TILT_IN_DEFAULT 12
#endif

// rate giving the same head speed as the original mixer, which stepped
// 300us of servo travel per second at 4.7336us per degree
#ifndef AP_PERIPH_WAND_RATE_DEFAULT
#define AP_PERIPH_WAND_RATE_DEFAULT 63.4
#endif

// head travel at full output deflection, from a measured 45 degrees at an
// output of 0.4260254
#ifndef AP_PERIPH_WAND_FULL_DEG_DEFAULT
#define AP_PERIPH_WAND_FULL_DEG_DEFAULT 105.63
#endif

const AP_Param::GroupInfo WandHead::var_info[] {
    // @Param: _ENABLE
    // @DisplayName: Wand head enable
    // @Description: Enable the articulated spray wand head controller. When enabled the actuator commands addressing WAND_PAN_IN and WAND_TILT_IN are consumed as rate demands instead of driving an output directly.
    // @Values: 0:Disabled,1:Enabled
    // @User: Standard
    // @RebootRequired: True
    AP_GROUPINFO_FLAGS("_ENABLE", 1, WandHead, enable, 0, AP_PARAM_FLAG_ENABLE),

    // @Param: _PAN_IN
    // @DisplayName: Wand pan input actuator id
    // @Description: DroneCAN actuator id carrying the pan axis rate demand. Must not be an id that is also routed to an output.
    // @Range: 1 32
    // @User: Standard
    AP_GROUPINFO("_PAN_IN", 2, WandHead, pan_in, AP_PERIPH_WAND_PAN_IN_DEFAULT),

    // @Param: _TILT_IN
    // @DisplayName: Wand tilt input actuator id
    // @Description: DroneCAN actuator id carrying the tilt axis rate demand. Must not be an id that is also routed to an output.
    // @Range: 1 32
    // @User: Standard
    AP_GROUPINFO("_TILT_IN", 3, WandHead, tilt_in, AP_PERIPH_WAND_TILT_IN_DEFAULT),

    // @Param: _OUT_A
    // @DisplayName: Wand output A actuator id
    // @Description: Actuator id driven with the first mixed head output. Route it to a pin by setting the matching SERVOn_FUNCTION to the corresponding RCIN value.
    // @Range: 1 32
    // @User: Standard
    AP_GROUPINFO("_OUT_A", 4, WandHead, out_a, 1),

    // @Param: _OUT_B
    // @DisplayName: Wand output B actuator id
    // @Description: Actuator id driven with the second mixed head output. Route it to a pin by setting the matching SERVOn_FUNCTION to the corresponding RCIN value.
    // @Range: 1 32
    // @User: Standard
    AP_GROUPINFO("_OUT_B", 5, WandHead, out_b, 2),

    // @Param: _PAN_RATE
    // @DisplayName: Wand pan rate
    // @Description: Head pan rate at full axis demand. A negative value reverses the axis.
    // @Units: deg/s
    // @Range: -360 360
    // @User: Standard
    AP_GROUPINFO("_PAN_RATE", 6, WandHead, pan_rate, AP_PERIPH_WAND_RATE_DEFAULT),

    // @Param: _TILT_RATE
    // @DisplayName: Wand tilt rate
    // @Description: Head tilt rate at full axis demand. A negative value reverses the axis.
    // @Units: deg/s
    // @Range: -360 360
    // @User: Standard
    AP_GROUPINFO("_TILT_RATE", 7, WandHead, tilt_rate, AP_PERIPH_WAND_RATE_DEFAULT),

    // @Param: _PAN_LIM
    // @DisplayName: Wand pan limit
    // @Description: Maximum head pan travel either side of centre.
    // @Units: deg
    // @Range: 0 180
    // @User: Standard
    AP_GROUPINFO("_PAN_LIM", 8, WandHead, pan_lim, 45),

    // @Param: _TILT_LIM
    // @DisplayName: Wand tilt limit
    // @Description: Maximum head tilt travel either side of centre.
    // @Units: deg
    // @Range: 0 180
    // @User: Standard
    AP_GROUPINFO("_TILT_LIM", 9, WandHead, tilt_lim, 45),

    // @Param: _DEADBAND
    // @DisplayName: Wand axis deadband
    // @Description: Axis demand below which the head is held still, as a fraction of full demand. Demand above the deadband is rescaled so travel starts at the deadband edge.
    // @Range: 0 0.5
    // @User: Standard
    AP_GROUPINFO("_DEADBAND", 10, WandHead, deadband, 0.01),

    // @Param: _FULL_DEG
    // @DisplayName: Wand travel at full output
    // @Description: Head travel produced by a full output deflection. This calibrates degrees of head movement onto output travel, which is then scaled by the output channel SERVOn_MIN, SERVOn_TRIM and SERVOn_MAX.
    // @Units: deg
    // @Range: 1 360
    // @User: Standard
    AP_GROUPINFO("_FULL_DEG", 11, WandHead, full_deg, AP_PERIPH_WAND_FULL_DEG_DEFAULT),

    // @Param: _MIX
    // @DisplayName: Wand output mixing
    // @Description: How the two head axes are mixed onto the outputs. Differential drives output A with tilt plus pan and output B with tilt minus pan, for a head whose axes share both actuators. Independent drives output A with pan and output B with tilt.
    // @Values: 0:Independent,1:Differential
    // @User: Standard
    AP_GROUPINFO("_MIX", 12, WandHead, mix, 1),

    // @Param: _TIMEOUT
    // @DisplayName: Wand axis command timeout
    // @Description: Time without an axis command after which the head stops being driven and WAND_FS_ACT is applied. Zero disables the timeout.
    // @Units: ms
    // @Range: 0 10000
    // @User: Standard
    AP_GROUPINFO("_TIMEOUT", 13, WandHead, timeout_ms, 500),

    // @Param: _FS_ACT
    // @DisplayName: Wand timeout action
    // @Description: Action taken when WAND_TIMEOUT expires. Hold leaves the head where it is. Centre returns the demanded position to zero at the configured rates.
    // @Values: 0:Hold position,1:Centre
    // @User: Standard
    AP_GROUPINFO("_FS_ACT", 14, WandHead, fs_action, 0),

    AP_GROUPEND
};

WandHead::WandHead(void)
{
    AP_Param::setup_object_defaults(this, var_info);
}

// map a one based actuator id onto the output function it drives
static SRV_Channel::Function wand_actuator_function(uint8_t actuator_id)
{
    return SRV_Channel::Function(SRV_Channel::k_rcin1 + actuator_id - 1);
}

/*
  apply the deadband and rescale so that travel begins at the deadband edge
  rather than stepping once the deadband is crossed
 */
static float wand_apply_deadband(float demand, float band)
{
    const float limited_band = constrain_float(band, 0, 0.9);
    const float magnitude = fabsf(demand);
    if (magnitude <= limited_band) {
        return 0;
    }
    const float scaled = (magnitude - limited_band) / (1.0 - limited_band);
    return is_negative(demand) ? -scaled : scaled;
}

bool WandHead::handle_actuator(uint8_t actuator_id, float command_value)
{
    if (!enable) {
        return false;
    }

    if (pan_in > 0 && actuator_id == uint8_t(pan_in.get())) {
        pan_cmd = command_value;
        last_cmd_ms = AP_HAL::millis();
        return true;
    }

    if (tilt_in > 0 && actuator_id == uint8_t(tilt_in.get())) {
        tilt_cmd = command_value;
        last_cmd_ms = AP_HAL::millis();
        return true;
    }

    return false;
}

bool WandHead::update(void)
{
    if (!enable) {
        return false;
    }

    if (out_a < 1 || out_b < 1) {
        return false;
    }

    const uint32_t now_ms = AP_HAL::millis();

    if (last_update_ms == 0) {
        // first call, establish the time base without integrating
        last_update_ms = now_ms;
        return false;
    }

    const float dt = (now_ms - last_update_ms) * 1.0e-3;
    last_update_ms = now_ms;
    if (!is_positive(dt)) {
        return false;
    }

    const uint16_t configured_timeout = timeout_ms > 0 ? uint16_t(timeout_ms.get()) : 0;
    if (configured_timeout != 0 && (now_ms - last_cmd_ms) >= configured_timeout) {
        // axis commands have stopped arriving
        pan_cmd = 0;
        tilt_cmd = 0;
        if (fs_action == 1) {
            pan_deg = 0;
            tilt_deg = 0;
        }
    }

    pan_deg = constrain_float(pan_deg + wand_apply_deadband(pan_cmd, deadband) * pan_rate * dt,
                              -pan_lim, pan_lim);
    tilt_deg = constrain_float(tilt_deg + wand_apply_deadband(tilt_cmd, deadband) * tilt_rate * dt,
                               -tilt_lim, tilt_lim);

    float a_deg;
    float b_deg;
    if (mix == 1) {
        a_deg = tilt_deg + pan_deg;
        b_deg = tilt_deg - pan_deg;
    } else {
        a_deg = pan_deg;
        b_deg = tilt_deg;
    }

    // degrees onto output travel. the channel SERVOn_MIN, SERVOn_TRIM and
    // SERVOn_MAX then place that travel in microseconds
    const float travel = is_positive(full_deg) ? full_deg : 1.0;
    SRV_Channels::set_output_norm(wand_actuator_function(out_a), constrain_float(a_deg / travel, -1, 1));
    SRV_Channels::set_output_norm(wand_actuator_function(out_b), constrain_float(b_deg / travel, -1, 1));

    return true;
}

void AP_Periph_FW::wand_update(void)
{
    if (wand.update()) {
#if AP_PERIPH_RC_OUT_ENABLED
        rcout_has_new_data_to_update = true;
#endif
    }
}

#endif // AP_PERIPH_WAND_ENABLED
