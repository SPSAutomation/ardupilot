#pragma once

#if AP_PERIPH_WAND_ENABLED

/*
  incremental two axis controller for an articulated spray wand head.

  Two normalised axis demands arrive as DroneCAN actuator commands and are
  treated as rate demands: each is integrated into a head position, limited,
  and then mixed onto the two output channels that drive the head. There is
  no position feedback, by design.
 */
class WandHead {
public:
    friend class AP_Periph_FW;

    WandHead(void);

    static const struct AP_Param::GroupInfo var_info[];

    // take an incoming actuator command if it addresses one of the
    // configured axis inputs. returns true if the command was consumed
    bool handle_actuator(uint8_t actuator_id, float command_value);

    // integrate the axis demands and drive the output channels.
    // returns true if the outputs were written
    bool update(void);

private:
    AP_Int8 enable;
    AP_Int8 pan_in;
    AP_Int8 tilt_in;
    AP_Int8 out_a;
    AP_Int8 out_b;
    AP_Float pan_rate;
    AP_Float tilt_rate;
    AP_Float pan_lim;
    AP_Float tilt_lim;
    AP_Float deadband;
    AP_Float full_deg;
    AP_Int8 mix;
    AP_Int16 timeout_ms;
    AP_Int8 fs_action;

    float pan_cmd;
    float tilt_cmd;
    float pan_deg;
    float tilt_deg;
    uint32_t last_cmd_ms;
    uint32_t last_update_ms;
};

#endif // AP_PERIPH_WAND_ENABLED
