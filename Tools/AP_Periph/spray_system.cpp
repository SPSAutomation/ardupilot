#include "AP_Periph.h"
#include <dronecan_msgs.h>

#include "AP_Periph.h"
#include "../../modules/DroneCAN/libcanard/canard.h"

#if AP_PERIPH_BFD_SPRAY_SYSTEM_ENABLED

#define GENERATOR_TELEMETRY_RATE_HZ 2

// Physical CAN interface indices used to restrict which bus a relay is transmitted out of (via
// canard_broadcast()'s iface_mask). hwdef.dat has "CAN_ORDER 2 1", which makes instance.index 0 map
// to physical CAN2 and instance.index 1 map to physical CAN1 (confirmed by tracing
// ChibiOS::CANIface's default-constructor index assignment against HAL_CAN_BASE_LIST). The GX16
// generator extender is wired to CAN1; CAN2 is the shared bus to the other spray board. Which node a
// relay is *accepted from* is a separate check, done via SPRAY_GEN_ID/SPRAY_FC_ID below rather than
// by bus, since CanardRxTransfer carries no interface information at all.
#define GENERATOR_CAN_IFACE  1 /* CAN1 */
#define SHARED_BUS_CAN_IFACE 0 /* CAN2 */

void AP_Periph_FW::spray_system_init()
{
    spray_system.init(spray_system_send_routine_complete_message);
}

void AP_Periph_FW::spray_system_update()
{
    spray_system.update();
}

void AP_Periph_FW::spray_system_send_routine_complete_message(float amount_sprayed_ml,
                                                              uint32_t time_taken_ms,
                                                              bool within_range)
{
    uint8_t routine_complete_buffer[COM_SPSAUTOMATION_SPRAYSYSTEM_SPRAYROUTINECOMPLETE_MAX_SIZE];
    com_spsautomation_spraysystem_SprayRoutineComplete routine_complete_msg;
    routine_complete_msg.avg_flow_rate_ml_min = static_cast<uint16_t>(amount_sprayed_ml * 60000 / (time_taken_ms));
    routine_complete_msg.amount_sprayed_ml = amount_sprayed_ml;
    routine_complete_msg.time_taken_ms = time_taken_ms;
    routine_complete_msg.routine_within_threshold = within_range;
    routine_complete_msg.source_node_id = 0; // Not required for message

    uint16_t total_size = com_spsautomation_spraysystem_SprayRoutineComplete_encode(
            &routine_complete_msg,
            routine_complete_buffer,
            !periph.canfdout());

    periph.canard_broadcast(
            COM_SPSAUTOMATION_SPRAYSYSTEM_SPRAYROUTINECOMPLETE_SIGNATURE,
            COM_SPSAUTOMATION_SPRAYSYSTEM_SPRAYROUTINECOMPLETE_ID,
            CANARD_TRANSFER_PRIORITY_LOW,
            routine_complete_buffer,
            total_size);
}

void AP_Periph_FW::spray_system_send_status()
{
    /* Encode and send out status messages */
    /* Pressure sensor */
    uint8_t pressure_buffer[COM_SPSAUTOMATION_SPRAYSYSTEM_PRESSURESENSORSTATUS_MAX_SIZE];
    com_spsautomation_spraysystem_PressureSensorStatus pressure_status;
    pressure_status.pressure_psi = spray_system.get_current_pressure_psi();
    pressure_status.temperature_c = spray_system.get_current_temperature_c();

    uint16_t total_size = com_spsautomation_spraysystem_PressureSensorStatus_encode(
            &pressure_status,
            pressure_buffer,
            !periph.canfdout());

    canard_broadcast(COM_SPSAUTOMATION_SPRAYSYSTEM_PRESSURESENSORSTATUS_SIGNATURE,
                    COM_SPSAUTOMATION_SPRAYSYSTEM_PRESSURESENSORSTATUS_ID,
                    CANARD_TRANSFER_PRIORITY_LOW,
                    pressure_buffer,
                    total_size);

    /* Flow controller status */
    uint8_t flow_buffer[COM_SPSAUTOMATION_SPRAYSYSTEM_FLOWNOZSTATUS_MAX_SIZE];
    com_spsautomation_spraysystem_FlowNozStatus flow_status;
    flow_status.flow_rate_ml_min = spray_system.get_current_flow_rate_ml_min();
    flow_status.amount_flowed_ml = spray_system.get_amount_flowed_ml();
    flow_status.time_spraying_ms = spray_system.get_current_spray_time_ms();
    flow_status.nozzle_state = spray_system.get_spray_nozzle_state();
    flow_status.source_node_id = 0; // Not required for message

    total_size = com_spsautomation_spraysystem_FlowNozStatus_encode(
            &flow_status,
            flow_buffer,
            !periph.canfdout());

    canard_broadcast(COM_SPSAUTOMATION_SPRAYSYSTEM_FLOWNOZSTATUS_SIGNATURE,
                     COM_SPSAUTOMATION_SPRAYSYSTEM_FLOWNOZSTATUS_ID,
                     CANARD_TRANSFER_PRIORITY_LOW,
                     flow_buffer,
                     total_size);

    /* Pump status */
    uint8_t pump_buffer[COM_SPSAUTOMATION_SPRAYSYSTEM_PUMPSTATUS_MAX_SIZE];
    com_spsautomation_spraysystem_PumpStatus pump_status;
    pump_status.speed = spray_system.get_current_pump_speed();
    pump_status.pump_state = spray_system.get_pump_enabled();
    pump_status.source_node_id = 0; // Not required for message

    total_size = com_spsautomation_spraysystem_PumpStatus_encode(
            &pump_status,
            pump_buffer,
            !periph.canfdout());

    canard_broadcast(COM_SPSAUTOMATION_SPRAYSYSTEM_PUMPSTATUS_SIGNATURE,
                     COM_SPSAUTOMATION_SPRAYSYSTEM_PUMPSTATUS_ID,
                     CANARD_TRANSFER_PRIORITY_LOW,
                     pump_buffer,
                     total_size);
}

void AP_Periph_FW::spray_system_handle_global_timesync_message(CanardInstance * canard_instance,
                                                     CanardRxTransfer * transfer)
{
    uavcan_protocol_GlobalTimeSync msg;
    int64_t time_offset_us = 0;
    uint64_t rx_timestamp;

    if (uavcan_protocol_GlobalTimeSync_decode(transfer, &msg))
    {
        /* Failed to decode message */
        return;
    }

    rx_timestamp = transfer->timestamp_usec;

    /* If the timestamp is 0, this is the first time sync message we've received */
    if (msg.previous_transmission_timestamp_usec != 0) {
        time_offset_us = msg.previous_transmission_timestamp_usec - last_sync_rx_timestamp;
        spray_system.set_time_offset(time_offset_us);
    }

    last_sync_rx_timestamp = rx_timestamp;
}

void AP_Periph_FW::spray_system_handle_pump_control_message(CanardInstance * canard_instance,
                                              CanardRxTransfer * transfer)
{
    uint8_t response_buffer[COM_SPSAUTOMATION_SPRAYSYSTEM_PUMPCONTROL_RESPONSE_MAX_SIZE];
    com_spsautomation_spraysystem_PumpControlRequest msg;
    com_spsautomation_spraysystem_PumpControlResponse response_msg;

    if (com_spsautomation_spraysystem_PumpControlRequest_decode(transfer, &msg)) {
        /* Unable to decode message */
        return;
    }

    response_msg.success = true;

    if (!msg.pump_active)
    {
        /* Ignore speed if disabling the pump */
        spray_system.set_pump_enabled(false);
    }
    else
    {
        if (!spray_system.set_pump_speed(msg.speed))
        {
            /* Invalid speed setting */
            response_msg.success = false;
        }
        else
        {
            /* Speed setting was accepted, turn on pump */
            spray_system.set_pump_enabled(true);
        }
    }

    /* Encode and send response */
    uint16_t total_size = com_spsautomation_spraysystem_PumpControlResponse_encode(
            &response_msg,
            response_buffer,
            !periph.canfdout());

    canard_respond(canard_instance,
                   transfer,
                   COM_SPSAUTOMATION_SPRAYSYSTEM_PUMPCONTROL_RESPONSE_SIGNATURE,
                   COM_SPSAUTOMATION_SPRAYSYSTEM_PUMPCONTROL_RESPONSE_ID,
                   response_buffer,
                   total_size);
}

void AP_Periph_FW::spray_system_handle_nozzle_control_message(CanardInstance * canard_instance,
                                                    CanardRxTransfer * transfer)
{
    uint8_t response_buffer[COM_SPSAUTOMATION_SPRAYSYSTEM_NOZZLEMANUALCONTROL_RESPONSE_MAX_SIZE];
    com_spsautomation_spraysystem_NozzleManualControlRequest msg;
    com_spsautomation_spraysystem_NozzleManualControlResponse response;

    /* Decode request message */
    if (com_spsautomation_spraysystem_NozzleManualControlRequest_decode(transfer, &msg))
    {
        /* Failed to decode message */
        return;
    }

    /* Frequency and duty cycle fields are deprecated, only care about actuate_nozzle */
    if (msg.actuate_nozzle) {
        /* Open spray nozzle, close return line */
        spray_system.set_spray_nozzle_open(true);
        spray_system.set_return_line_open(false);
    }
    else
    {
        /* Close spray nozzle, open return line */
        spray_system.set_spray_nozzle_open(false);
        spray_system.set_return_line_open(true);
    }

    /* Encode and send response */
    response.success = true;

    uint16_t total_size = com_spsautomation_spraysystem_NozzleManualControlResponse_encode(
            &response,
            response_buffer,
            !periph.canfdout());

    canard_respond(canard_instance,
                   transfer,
                   COM_SPSAUTOMATION_SPRAYSYSTEM_NOZZLEMANUALCONTROL_RESPONSE_SIGNATURE,
                   COM_SPSAUTOMATION_SPRAYSYSTEM_NOZZLEMANUALCONTROL_RESPONSE_ID,
                   response_buffer,
                   total_size);
}

void AP_Periph_FW::spray_system_handle_schedule_routine_message(CanardInstance * canard_instance,
                                                  CanardRxTransfer * transfer)
{
    uint8_t response_buffer[COM_SPSAUTOMATION_SPRAYSYSTEM_FLOWNOZCONTROL_RESPONSE_MAX_SIZE];
    com_spsautomation_spraysystem_FlowNozControlRequest msg;
    com_spsautomation_spraysystem_FlowNozControlResponse response;

    /* Decode incoming mesage */
    if (com_spsautomation_spraysystem_FlowNozControlRequest_decode(transfer, &msg))
    {
        /* Failed to decode message */
        return;
    }

    SprayRoutine new_routine = {
            .desired_spray_ml = msg.desired_spray_ml,
            .desired_flow_rate_ml_min = msg.desired_flow_rate_ml_min,
            .time_allowed_ms = msg.time_allowed_ms,
            .start_time_ms = msg.start_time_utc_ms
    };

    bool success = true;

    if (spray_system.enqueue_spray_routine(new_routine) != SprayScheduleResult::SUCCESS)
    {
        success = false;
    }

    /* Encode and send response */
    response.success = success;

    uint16_t total_size = com_spsautomation_spraysystem_FlowNozControlResponse_encode(
            &response,
            response_buffer,
            !periph.canfdout());

    canard_respond(canard_instance,
                   transfer,
                   COM_SPSAUTOMATION_SPRAYSYSTEM_FLOWNOZCONTROL_RESPONSE_SIGNATURE,
                   COM_SPSAUTOMATION_SPRAYSYSTEM_FLOWNOZCONTROL_RESPONSE_ID,
                   response_buffer,
                   total_size);
}

void AP_Periph_FW::spray_system_handle_gx16extender_info_message(CanardInstance * canard_instance,
                                                                CanardRxTransfer * transfer)
{
    /* Only relay telemetry that genuinely came from the generator extender unit, and send the relay
     * only out CAN2 (the shared bus). canard_broadcast() always stamps the relaying node's own node
     * ID as source, so a peer spray board's relay of this same message is never mistaken for a fresh
     * one here - it would carry the peer's node ID, not SPRAY_GEN_ID. */
    if (transfer->source_node_id != spray_system.get_generator_node_id()) {
        return;
    }

    /* Ensure that enough time has passed since the last message of this type and rebroadcast */
    if (AP_HAL::millis() - last_generator_telem_timestamp >= (1000 / GENERATOR_TELEMETRY_RATE_HZ))
    {
        /* GX16ExtenderInfo (47 bytes) always spans multiple CAN frames, so transfer->payload_head
         * only holds the first few bytes; the rest lives in payload_middle/payload_tail. Decode and
         * re-encode into a flat buffer instead of forwarding payload_head/payload_len directly, which
         * read past the head buffer and rebroadcast garbage trailing bytes. */
        com_aeronavics_GX16ExtenderInfo msg;
        if (com_aeronavics_GX16ExtenderInfo_decode(transfer, &msg)) {
            /* Failed to decode message */
            return;
        }

        uint8_t buffer[COM_AERONAVICS_GX16EXTENDERINFO_MAX_SIZE];
        uint32_t total_size = com_aeronavics_GX16ExtenderInfo_encode(&msg, buffer, !periph.canfdout());

        canard_broadcast(COM_AERONAVICS_GX16EXTENDERINFO_SIGNATURE,
                    COM_AERONAVICS_GX16EXTENDERINFO_ID,
                    CANARD_TRANSFER_PRIORITY_LOW,
                    buffer,
                    total_size,
                    (1U << SHARED_BUS_CAN_IFACE));

        last_generator_telem_timestamp = AP_HAL::millis();
    }
}

void AP_Periph_FW::spray_system_handle_gx16extender_control_message(CanardInstance* instance,
                                                                     CanardRxTransfer* transfer)
{
    /* Only relay control commands that genuinely came from the flight controller, and send the
     * relay only out CAN1 (the generator's dedicated link). */
    if (transfer->source_node_id != spray_system.get_fc_node_id()) {
        return;
    }

    /* Rebroadcast control message to generator */
    canard_broadcast(COM_AERONAVICS_GX16EXTENDERCTRL_SIGNATURE,
        COM_AERONAVICS_GX16EXTENDERCTRL_ID,
        CANARD_TRANSFER_PRIORITY_LOW,
        transfer->payload_head,
        transfer->payload_len,
        (1U << GENERATOR_CAN_IFACE));
}

#endif
