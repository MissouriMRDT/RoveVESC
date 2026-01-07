#include "VescCAN.h"
#include "crc.h"
#include <stdint.h>
#include <vesc_can_sdk.h>

// ============================================================================
// Debug Helper Functions
// ============================================================================

/**
 * Get current timestamp string
 */
static const char *vesc_debug_get_timestamp(void) {
    static char timestamp[32];
    time_t now = time(NULL);
    struct tm *tm_info = localtime(&now);
    strftime(timestamp, sizeof(timestamp), "%H:%M:%S", tm_info);
    return timestamp;
}

/**
 * Debug output function
 */
static void vesc_debug_output(const char *format, ...) {
    if (!m_debugState.enabled) {
        return;
    }

    char buffer[512];
    va_list args;
    va_start(args, format);
    vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);

    if (m_debugState.config.output_func) {
        m_debugState.config.output_func(buffer);
    } else {
        printf("%s", buffer);
    }
}

/**
 * Check if debug category is enabled
 */
static bool vesc_debug_category_enabled(uint16_t category) {
    return m_debugState.enabled && (m_debugState.config.categories & category) != 0;
}

/**
 * Print hex dump of data
 */
static void vesc_debug_hex_dump(const char *prefix, uint8_t *data, uint8_t len) {
    if (!m_debugState.enabled || m_debugState.config.level < VESC_DEBUG_DETAILED) {
        return;
    }

    // Handle NULL data case (e.g., for PING packets)
    if (!data) {
        vesc_debug_output("%s(no data)\n", prefix);
        return;
    }

    char hex_line[128];
    char ascii_line[64];
    int hex_pos = 0;
    int ascii_pos = 0;

    vesc_debug_output("%s", prefix);

    for (int i = 0; i < len; i++) {
        // Add hex byte
        hex_pos += snprintf(hex_line + hex_pos, sizeof(hex_line) - hex_pos, "%02X ", data[i]);

        // Add ASCII character
        ascii_pos += snprintf(ascii_line + ascii_pos, sizeof(ascii_line) - ascii_pos, "%c",
                              (data[i] >= 32 && data[i] <= 126) ? data[i] : '.');

        // Print line every 16 bytes or at end
        if ((i + 1) % 16 == 0 || i == len - 1) {
            // Pad hex line to 48 characters
            while (hex_pos < 48) {
                hex_pos += snprintf(hex_line + hex_pos, sizeof(hex_line) - hex_pos, " ");
            }
            vesc_debug_output("  %s  |%s|\n", hex_line, ascii_line);
            hex_pos = 0;
            ascii_pos = 0;
        }
    }
}

/**
 * Get command name string
 */
static const char *vesc_debug_get_command_name(uint8_t command) {
    switch (command) {
    case COMM_FW_VERSION:
        return "FW_VERSION";
    case COMM_GET_VALUES:
        return "GET_VALUES";
    case COMM_GET_MCC_CONFIG:
        return "GET_MCC_CONFIG";
    case COMM_REBOOT:
        return "REBOOT";
    case COMM_DETECT_MOTOR_R_L:
        return "DETECT_MOTOR_R_L";
    case COMM_DETECT_MOTOR_PARAM:
        return "DETECT_MOTOR_PARAM";
    case COMM_DETECT_MOTOR_FLUX_LINKAGE:
        return "DETECT_MOTOR_FLUX_LINKAGE";
    case COMM_GET_DECODED_ADC:
        return "GET_DECODED_ADC";
    case COMM_GET_DECODED_PPM:
        return "GET_DECODED_PPM";
    case COMM_GET_DECODED_CHUK:
        return "GET_DECODED_CHUK";
    case COMM_FORWARD_CAN:
        return "FORWARD_CAN";
    case COMM_SET_CHUCK_DATA:
        return "SET_CHUCK_DATA";
    case COMM_CAN_UPDATE_BAUD_ALL:
        return "CAN_UPDATE_BAUD_ALL";
    default:
        return "UNKNOWN";
    }
}

/**
 * Get CAN packet type name string
 */
static const char *vesc_debug_get_packet_name(uint8_t packet_type) {
    switch (packet_type) {
    case CAN_PACKET_SET_DUTY:
        return "SET_DUTY";
    case CAN_PACKET_SET_CURRENT:
        return "SET_CURRENT";
    case CAN_PACKET_SET_CURRENT_BRAKE:
        return "SET_CURRENT_BRAKE";
    case CAN_PACKET_SET_RPM:
        return "SET_RPM";
    case CAN_PACKET_SET_POS:
        return "SET_POS";
    case CAN_PACKET_FILL_RX_BUFFER:
        return "FILL_RX_BUFFER";
    case CAN_PACKET_FILL_RX_BUFFER_LONG:
        return "FILL_RX_BUFFER_LONG";
    case CAN_PACKET_PROCESS_RX_BUFFER:
        return "PROCESS_RX_BUFFER";
    case CAN_PACKET_PROCESS_SHORT_BUFFER:
        return "PROCESS_SHORT_BUFFER";
    case CAN_PACKET_STATUS:
        return "STATUS";
    case CAN_PACKET_STATUS_2:
        return "STATUS_2";
    case CAN_PACKET_STATUS_3:
        return "STATUS_3";
    case CAN_PACKET_STATUS_4:
        return "STATUS_4";
    case CAN_PACKET_STATUS_5:
        return "STATUS_5";
    case CAN_PACKET_STATUS_6:
        return "STATUS_6";
    case CAN_PACKET_PING:
        return "PING";
    case CAN_PACKET_PONG:
        return "PONG";
    case CAN_PACKET_UPDATE_BAUD:
        return "UPDATE_BAUD";
    default:
        return "UNKNOWN";
    }
}

// ============================================================================
// Internal Functions
// ============================================================================

/**
 * Send CAN packet with extended ID
 */
bool VescCAN::sendPacket(uint32_t id, uint8_t *data, uint8_t len) {

    // Debug output for CAN transmission
    if (vesc_debug_category_enabled(VESC_DEBUG_CAN)) {
        uint8_t controller_id = id & 0xFF;
        uint8_t packet_type = (id >> 8) & 0xFF;
        const char *timestamp = m_debugState.config.enable_timestamps ? vesc_debug_get_timestamp() : "";
        const char *packet_name = vesc_debug_get_packet_name(packet_type);

        if (m_debugState.config.level >= VESC_DEBUG_DETAILED) {
            vesc_debug_output("[%s] CAN TX: ID=0x%03X (VESC#%d, %s), Len=%d\n", timestamp, id, controller_id,
                              packet_name, len);
            vesc_debug_hex_dump("  Data: ", data, len);
        } else {
            vesc_debug_output("[%s] CAN TX: VESC#%d %s (%d bytes)\n", timestamp, controller_id, packet_name, len);
        }

        // Update statistics
        if (m_debugState.config.enable_statistics) {
            m_debugState.stats.can_tx_count++;
            m_debugState.stats.total_tx_bytes += len;
        }
    }

    CANMessage packet{
        .ext = true,
        .idx = id,
        .len = len,
    };
    memcpy(packet.data, data, len);
    return m_canPort->tryToSend(packet);
}

/**
 * Send buffer using VESC packet fragmentation protocol
 */
void VescCAN::sendBuffer(uint8_t controller_id, uint8_t *data, uint32_t len) {
    if (len <= 6) {
        // Calculate CRC for the payload
        uint8_t index = len;
        uint16_t crc = crc16(data, len);
        data[index++] = (uint8_t)(crc >> 8);
        data[index++] = (uint8_t)(crc & 0xFF);

        // Append stop byte (char 3)
        data[index++] = 3;

        // Buffer command structure is as follows for short buffer:
        // 0: identifier of sending controller
        // 1: flag to indicate if a result should be sent (possible values: 0, 1, 2, default is 0)
        // 2: command such as COMM_GET_VALUES or COMM_FW_VERSION
        uint8_t short_buffer[8];
        short_buffer[0] = m_localId; // Use sender ID for first byte
        short_buffer[1] = 0; // Flag to indicate if a result should be sent (possible values: 0, 1, 2, default is 0)
        memcpy(short_buffer + 2, data, index);

        uint32_t can_id = controller_id | ((uint32_t)CAN_PACKET_PROCESS_SHORT_BUFFER << 8);
        sendPacket(can_id, short_buffer, index + 1);
    } else {
        // Long packet - fragment
        uint8_t send_buffer[8];
        uint32_t end_a = 0;

        uint8_t command = data[0];

        // Send first 255 bytes in 7-byte chunks
        for (unsigned int i = 0; i < len; i += 7) {
            if (i > 255) {
                break;
            }

            end_a = i + 7;
            uint8_t send_len = 7;
            send_buffer[0] = i;

            if ((i + 7) <= len) {
                memcpy(send_buffer + 1, data + i, send_len);
            } else {
                send_len = len - i;
                memcpy(send_buffer + 1, data + i, send_len);
            }

            uint32_t can_id = controller_id | ((uint32_t)CAN_PACKET_FILL_RX_BUFFER << 8);
            sendPacket(can_id, send_buffer, send_len + 1);
        }

        // Send remaining bytes in 6-byte chunks
        for (uint32_t i = end_a; i < len; i += 6) {
            uint8_t send_len = 6;
            send_buffer[0] = i >> 8;
            send_buffer[1] = i & 0xFF;

            if ((i + 6) <= len) {
                memcpy(send_buffer + 2, data + i, send_len);
            } else {
                send_len = len - i;
                memcpy(send_buffer + 2, data + i, send_len);
            }

            uint32_t can_id = controller_id | ((uint32_t)CAN_PACKET_FILL_RX_BUFFER_LONG << 8);
            sendPacket(can_id, send_buffer, send_len + 2);
        }

        // Send process command
        int32_t index = 0;
        memset(send_buffer, 0, sizeof(send_buffer));
        send_buffer[index++] = m_localId; // Use sender ID for first byte
        send_buffer[index++] = 0;         // Command should be processed by the receiver
        send_buffer[index++] = (uint8_t)(len >> 8);
        send_buffer[index++] = (uint8_t)(len & 0xFF);

        uint16_t crc = crc16(data, len);
        send_buffer[index++] = (uint8_t)(crc >> 8);
        send_buffer[index++] = (uint8_t)(crc & 0xFF);

        if (vesc_debug_category_enabled(VESC_DEBUG_CAN)) {
            uint16_t length = (send_buffer[2] << 8) | send_buffer[3];
            uint16_t crc_rx = (send_buffer[4] << 8) | send_buffer[5];
            const char *timestamp = m_debugState.config.enable_timestamps ? vesc_debug_get_timestamp() : "";
            vesc_debug_output(
                "[%s] Finalizing packet: VESC#%d %s \n(payload=%d bytes, total_for_this_packet=%d bytes, \n\tsend_buffer_byte_1=0x%02X, \n\tsend_buffer_byte_2=0x%02X, \n\tsend_buffer_byte_3=0x%02X, \n\tsend_buffer_byte_4=0x%02X, \n\tlength_calculated=%d, \n\tcrc_calculated=0x%04X, \n\tcrc_rx=0x%04X)\n",
                timestamp, controller_id, vesc_debug_get_command_name(command), (int)len, (int)len, send_buffer[1],
                send_buffer[2], send_buffer[3], send_buffer[4], length, crc, crc_rx);
        }

        uint32_t can_id = controller_id | ((uint32_t)CAN_PACKET_PROCESS_RX_BUFFER << 8);
        sendPacket(can_id, send_buffer, index++);
    }
}

void VescCAN::processFrameAndStoreInfo(uint8_t command, uint8_t *data, uint8_t len) {
    if (command == COMM_DETECT_MOTOR_R_L) {
        parseMotorRLResponse(data, len, m_motorRLResponse);
    } else if (command == COMM_DETECT_MOTOR_FLUX_LINKAGE) {
        parseFluxLinkageResponse(data, len, m_fluxLinkageResponse);
    } else if (command == COMM_DETECT_MOTOR_FLUX_LINKAGE_OPENLOOP) {
        parseFluxLinkageOpenloopResponse(data, len, m_fluxLinkageOpenloopResponse);
    }
}

/**
 * Process received CAN frame
 */
void VescCAN::processFrameInternal(uint32_t id, uint8_t *data, uint8_t len) {
    uint8_t controller_id = id & 0xFF;
    uint8_t packet_type = (id >> 8) & 0xFF;

    // Debug output for CAN reception
    if (vesc_debug_category_enabled(VESC_DEBUG_CAN)) {
        const char *timestamp = m_debugState.config.enable_timestamps ? vesc_debug_get_timestamp() : "";
        const char *packet_name = vesc_debug_get_packet_name(packet_type);

        if (m_debugState.config.level >= VESC_DEBUG_DETAILED) {
            vesc_debug_output("[%s] CAN RX: ID=0x%03X (VESC#%d, %s), Len=%d\n", timestamp, id, controller_id,
                              packet_name, len);
            vesc_debug_hex_dump("  Data: ", data, len);
        } else {
            vesc_debug_output("[%s] CAN RX: VESC#%d %s (%d bytes)\n", timestamp, controller_id, packet_name, len);
        }

        // Update statistics
        if (m_debugState.config.enable_statistics) {
            m_debugState.stats.can_rx_count++;
            m_debugState.stats.total_rx_bytes += len;
        }
    }

    switch (packet_type) {
    case CAN_PACKET_FILL_RX_BUFFER: {
        if (len < 1) {
            printf("Buffer underflow: len=%d\n", len);
            return;
        }
        uint8_t offset = data[0];
        if (offset < 255) {
            if (vesc_debug_category_enabled(VESC_DEBUG_BUFFERS)) {
                vesc_debug_output("Buffer[%d]: active=%s, controller_id=%d, offset=%d\n", m_localId,
                                  m_rxBufferActive ? "true" : "false", m_remoteId, m_rxBufferOffset);
            }

            if (offset + len - 1 < VESC_RX_BUFFER_SIZE) {
                memcpy(m_rxBuffer + offset, data + 1, len - 1);

                // Debug output for buffer operation
                if (vesc_debug_category_enabled(VESC_DEBUG_BUFFERS)) {
                    const char *timestamp = m_debugState.config.enable_timestamps ? vesc_debug_get_timestamp() : "";
                    vesc_debug_output("[%s] Buffer: VESC#%d FILL_RX_BUFFER offset=%d, len=%d\n", timestamp,
                                      controller_id, offset, len - 1);
                }
            } else {
                if (vesc_debug_category_enabled(VESC_DEBUG_ERRORS)) {
                    const char *timestamp = m_debugState.config.enable_timestamps ? vesc_debug_get_timestamp() : "";
                    vesc_debug_output(
                        "[%s] Buffer Error: VESC#%d FILL_RX_BUFFER invalid offset=%d, len=%d, rx_buffer_size=%d, buf_is_active=%d, buf_controller_id=%d\n",
                        timestamp, controller_id, offset, len, VESC_RX_BUFFER_SIZE, m_rxBufferActive, m_remoteId);

                    if (m_debugState.config.enable_statistics) {
                        m_debugState.stats.error_count++;
                    }
                } else {
                    printf("Buffer overflow: offset=%d, len=%d\n", offset, len);
                }
            }
        } else {
            printf("Buffer overflow: offset=%d, len=%d\n", offset, len);
        }
    } break;

    case CAN_PACKET_FILL_RX_BUFFER_LONG: {
        if (len < 2) {
            printf("Buffer underflow: len=%d\n", len);
            return;
        }
        uint16_t offset = (data[0] << 8) | data[1];
        if (offset >= 255 && offset + len - 2 < VESC_RX_BUFFER_SIZE) {
            // Find buffer for this controller
            int buf_idx = -1;
            for (int i = 0; i < VESC_RX_BUFFER_NUM; i++) {
                if (sdk_state.rx_buffers[i].active && sdk_state.rx_buffers[i].controller_id == controller_id) {
                    buf_idx = i;
                    break;
                }
            }

            // If no active buffer found for this controller, allocate one
            if (buf_idx < 0) {
                for (int i = 0; i < VESC_RX_BUFFER_NUM; i++) {
                    if (!sdk_state.rx_buffers[i].active) {
                        buf_idx = i;
                        sdk_state.rx_buffers[i].active = true;
                        sdk_state.rx_buffers[i].controller_id = controller_id;
                        sdk_state.rx_buffers[i].offset = 0;

                        // Debug output for buffer allocation
                        if (vesc_debug_category_enabled(VESC_DEBUG_BUFFERS)) {
                            const char *timestamp =
                                m_debugState.config.enable_timestamps ? vesc_debug_get_timestamp() : "";
                            vesc_debug_output("[%s] Buffer: VESC#%d allocated buffer[%d] for FILL_RX_BUFFER_LONG\n",
                                              timestamp, controller_id, i);
                        }
                        break;
                    }
                }
            }

            if (buf_idx >= 0) {
                memcpy(sdk_state.rx_buffers[buf_idx].buffer + offset, data + 2, len - 2);

                // Debug output for buffer operation
                if (vesc_debug_category_enabled(VESC_DEBUG_BUFFERS)) {
                    const char *timestamp = m_debugState.config.enable_timestamps ? vesc_debug_get_timestamp() : "";
                    vesc_debug_output("[%s] Buffer: VESC#%d FILL_RX_BUFFER_LONG offset=%d, len=%d\n", timestamp,
                                      controller_id, offset, len - 2);
                }
            } else if (vesc_debug_category_enabled(VESC_DEBUG_ERRORS)) {
                const char *timestamp = m_debugState.config.enable_timestamps ? vesc_debug_get_timestamp() : "";
                if (buf_idx < 0) {
                    vesc_debug_output("[%s] Buffer Error: VESC#%d FILL_RX_BUFFER_LONG no free buffer available\n",
                                      timestamp, controller_id);
                } else {
                    vesc_debug_output(
                        "[%s] Buffer Error: VESC#%d FILL_RX_BUFFER_LONG buffer overflow (offset=%d, data_len=%d, max_offset=%d, buffer_size=%d)\n",
                        timestamp, controller_id, offset, len - 2, offset + len - 2, VESC_RX_BUFFER_SIZE);
                }

                if (m_debugState.config.enable_statistics) {
                    m_debugState.stats.error_count++;
                }
            }
        } else {
            printf("Buffer overflow: offset=%d, len=%d\n", offset, len);
        }
    } break;

    case CAN_PACKET_PROCESS_RX_BUFFER: {
        if (len < 6) {
            printf("Buffer underflow: len=%d\n", len);
            return;
        }

        // Add defensive checks for data array access
        if (!data) {
            printf("PROCESS_RX_BUFFER: data is NULL\n");
            return;
        }

        // uint8_t last_identifier_of_controller = data[0];
        uint8_t send_flag = data[1];
        uint16_t length = (data[2] << 8) | data[3];
        uint16_t crc_rx = (data[4] << 8) | data[5];

        // Add debug output for incoming packet
        if (vesc_debug_category_enabled(VESC_DEBUG_BUFFERS)) {
            const char *timestamp = m_debugState.config.enable_timestamps ? vesc_debug_get_timestamp() : "";
            vesc_debug_output("[%s] PROCESS_RX_BUFFER: VESC#%d, send_flag=0x%02X, length=%d, crc_rx=0x%04X\n",
                              timestamp, controller_id, send_flag, length, crc_rx);
        }

        // Find buffer for this controller
        int buf_idx = -1;
        for (int i = 0; i < VESC_RX_BUFFER_NUM; i++) {
            if (sdk_state.rx_buffers[i].active && sdk_state.rx_buffers[i].controller_id == controller_id) {
                buf_idx = i;
                break;
            }
        }

        // Add debug output for buffer search
        if (vesc_debug_category_enabled(VESC_DEBUG_BUFFERS)) {
            const char *timestamp = m_debugState.config.enable_timestamps ? vesc_debug_get_timestamp() : "";
            vesc_debug_output("[%s] PROCESS_RX_BUFFER: VESC#%d buffer search result: buf_idx=%d\n", timestamp,
                              controller_id, buf_idx);
        }

        if (buf_idx >= 0 && length <= VESC_RX_BUFFER_SIZE) {
            // Add defensive check for buffer access
            if (buf_idx >= VESC_RX_BUFFER_NUM) {
                printf("PROCESS_RX_BUFFER: Invalid buf_idx=%d, max=%d\n", buf_idx, VESC_RX_BUFFER_NUM);
                return;
            }

            if (vesc_debug_category_enabled(VESC_DEBUG_BUFFERS)) {
                const char *timestamp = m_debugState.config.enable_timestamps ? vesc_debug_get_timestamp() : "";
                vesc_debug_output("[%s] PROCESS_RX_BUFFER: VESC#%d calculating CRC for length=%d\n", timestamp,
                                  controller_id, length);

                if (m_debugState.config.level >= VESC_DEBUG_DETAILED) {
                    vesc_debug_hex_dump("  Buffer data for CRC: ", sdk_state.rx_buffers[buf_idx].buffer, length);
                }
            }

            uint16_t crc_calc = crc16(sdk_state.rx_buffers[buf_idx].buffer, length);

            // Add debug output for CRC result
            if (vesc_debug_category_enabled(VESC_DEBUG_BUFFERS)) {
                const char *timestamp = m_debugState.config.enable_timestamps ? vesc_debug_get_timestamp() : "";
                vesc_debug_output("[%s] PROCESS_RX_BUFFER: VESC#%d CRC calc=0x%04X, rx=0x%04X, match=%s\n", timestamp,
                                  controller_id, crc_calc, crc_rx, (crc_calc == crc_rx) ? "true" : "false");
            }

            if (crc_calc == crc_rx) {
                uint8_t command = sdk_state.rx_buffers[buf_idx].buffer[0];

                // Debug output for response
                if (vesc_debug_category_enabled(VESC_DEBUG_RESPONSES)) {
                    const char *timestamp = m_debugState.config.enable_timestamps ? vesc_debug_get_timestamp() : "";
                    const char *command_name = vesc_debug_get_command_name(command);
                    vesc_debug_output("[%s] Response: VESC#%d %s (%d bytes)\n", timestamp, controller_id, command_name,
                                      length);

                    if (m_debugState.config.level >= VESC_DEBUG_DETAILED) {
                        vesc_debug_hex_dump("  Response Data: ", sdk_state.rx_buffers[buf_idx].buffer, length);
                    }

                    // Update statistics
                    if (m_debugState.config.enable_statistics) {
                        m_debugState.stats.response_count++;
                    }
                }

                // Valid packet - call callback
                if (buf_idx >= 0 && buf_idx < VESC_RX_BUFFER_NUM && length <= VESC_RX_BUFFER_SIZE) {
                    processFrameAndStoreInfo(controller_id, command, sdk_state.rx_buffers[buf_idx].buffer, length);
                    if (sdk_state.response_callback) {
                        // Add safety check for callback parameters
                        sdk_state.response_callback(controller_id, command, sdk_state.rx_buffers[buf_idx].buffer,
                                                    length);
                    }
                } else {
                    printf("ERROR: Invalid buffer access in callback (buf_idx=%d, length=%d)\n", buf_idx, length);
                }

            } else {
                // CRC error
                if (vesc_debug_category_enabled(VESC_DEBUG_ERRORS)) {
                    const char *timestamp = m_debugState.config.enable_timestamps ? vesc_debug_get_timestamp() : "";
                    vesc_debug_output("[%s] CRC Error: VESC#%d (calc=0x%04X, rx=0x%04X)\n", timestamp, controller_id,
                                      crc_calc, crc_rx);

                    if (m_debugState.config.enable_statistics) {
                        m_debugState.stats.crc_error_count++;
                        m_debugState.stats.error_count++;
                    }
                }
            }
            sdk_state.rx_buffers[buf_idx].active = false;
        } else if (vesc_debug_category_enabled(VESC_DEBUG_ERRORS)) {
            const char *timestamp = m_debugState.config.enable_timestamps ? vesc_debug_get_timestamp() : "";
            if (buf_idx < 0) {
                vesc_debug_output("[%s] Buffer Error: VESC#%d PROCESS_RX_BUFFER no active buffer found\n", timestamp,
                                  controller_id);
            } else {
                vesc_debug_output("[%s] Buffer Error: VESC#%d PROCESS_RX_BUFFER invalid length=%d, buffer_size=%d\n",
                                  timestamp, controller_id, length, VESC_RX_BUFFER_SIZE);
            }

            if (m_debugState.config.enable_statistics) {
                m_debugState.stats.error_count++;
            }
        }
    } break;

    case CAN_PACKET_PROCESS_SHORT_BUFFER: {
        if (len < 1) {
            printf("Buffer underflow: len=%d\n", len);
            return;
        }

        int index = 0;
        index++; // ignore controller_id
        index++; // ignore send_command_flag
        uint8_t command = data[index++];

        // Debug output for short buffer response
        if (vesc_debug_category_enabled(VESC_DEBUG_RESPONSES)) {
            const char *timestamp = m_debugState.config.enable_timestamps ? vesc_debug_get_timestamp() : "";
            const char *command_name = vesc_debug_get_command_name(command);
            vesc_debug_output("[%s] Short Response: VESC#%d %s (%d bytes)\n", timestamp, controller_id, command_name,
                              len - 1);

            if (m_debugState.config.level >= VESC_DEBUG_DETAILED) {
                vesc_debug_hex_dump("  Response Data: ", data + 1, len - 1);
            }

            // Update statistics
            if (m_debugState.config.enable_statistics) {
                m_debugState.stats.response_count++;
            }
        }

        processFrameAndStoreInfo(controller_id, packet_type, data, len);
        if (sdk_state.response_callback) {
            sdk_state.response_callback(controller_id, command, data + index, len - 3);
        } else {
            printf("No response callback: len=%d\n", len);
        }

    } break;

    default:
        // Debug output for direct packet
        if (vesc_debug_category_enabled(VESC_DEBUG_RESPONSES)) {
            const char *timestamp = m_debugState.config.enable_timestamps ? vesc_debug_get_timestamp() : "";
            const char *packet_name = vesc_debug_get_packet_name(packet_type);
            vesc_debug_output("[%s] Direct Packet: VESC#%d %s (%d bytes)\n", timestamp, controller_id, packet_name,
                              len);

            if (m_debugState.config.level >= VESC_DEBUG_DETAILED) {
                vesc_debug_hex_dump("  Packet Data: ", data, len);
            }

            // Update statistics
            if (m_debugState.config.enable_statistics) {
                m_debugState.stats.response_count++;
            }
        }

        // Direct packet - call callback
        processFrameAndStoreInfo(controller_id, packet_type, data, len);
        if (sdk_state.response_callback) {
            sdk_state.response_callback(controller_id, packet_type, data, len);
        }

        break;
    }
}

/**
 * Send command with CRC and stop byte
 */
static void vesc_send_command(uint8_t controller_id, uint8_t *data, uint32_t len) {
    uint8_t buffer[256]; // Adjust size as needed
    int32_t index = 0;

    // Copy data into buffer
    memcpy(buffer, data, len);
    index += len;

    // Debug output for command sending
    if (vesc_debug_category_enabled(VESC_DEBUG_COMMANDS) && len > 0) {
        const char *timestamp = m_debugState.config.enable_timestamps ? vesc_debug_get_timestamp() : "";
        const char *command_name = vesc_debug_get_command_name(data[0]);
        vesc_debug_output("[%s] Sending Command: VESC#%d %s (payload=%d bytes, total=%d bytes)\n", timestamp,
                          controller_id, command_name, (int)len, index);

        if (m_debugState.config.level >= VESC_DEBUG_VERBOSE) {
            vesc_debug_hex_dump("  Full Packet: ", buffer, index);
        }
    }

    // Use vesc_send_buffer for actual sending
    vesc_send_buffer(controller_id, buffer, index);
}

VescCAN::VescCAN(ACAN_T4 *port, uint8_t localId, uint8_t remoteId) {
    m_canPort = port;
    m_localId = localId;
    m_remoteId = remoteId;
}

// void VescCAN::setCanPort(FlexCAN_T4 *port) { m_canPort = port; }

// void VescCAN::setDebugPort(Stream* port) { debugPort = port; }

// ============================================================================
// Motor Control Functions
// ============================================================================

void VescCAN::setDuty(float duty) {
    uint8_t buffer[4];
    int32_t index = 0;
    vesc_buffer_append_int32(buffer, (int32_t)(duty * 100000.0f), &index);

    // Debug output for command
    if (vesc_debug_category_enabled(VESC_DEBUG_COMMANDS)) {
        const char *timestamp = m_debugState.config.enable_timestamps ? vesc_debug_get_timestamp() : "";
        vesc_debug_output("[%s] Command: VESC#%d SET_DUTY %.3f (%.1f%%)\n", timestamp, m_remoteId, (double)duty,
                          (double)(duty * 100.0f));

        if (m_debugState.config.level >= VESC_DEBUG_DETAILED) {
            vesc_debug_hex_dump("  Command Data: ", buffer, index);
        }

        // Update statistics
        if (m_debugState.config.enable_statistics) {
            m_debugState.stats.command_count++;
        }
    }

    uint32_t can_id = m_remoteId | ((uint32_t)CAN_PACKET_SET_DUTY << 8);
    sendPacket(can_id, buffer, index);
}

void VescCAN::setCurrent(float current) {}

void VescCAN::setBrakeCurrent(float brakeCurrent) {}

void VescCAN::setHandbrakeCurrent(float handbrakeCurrent) {}

void VescCAN::setRPM(float rpm) {}

// ============================================================================
// Motor Detection Functions
// ============================================================================

void VescCAN::detectMotorRL(void) {}

void VescCAN::detectMotorParam(float current, float minRPM, float lowDuty) {}

void VescCAN::detectMotorFluxLinkage(float current, float minRPM, float duty, float resistance) {}

void VescCAN::detectMotorFluxLinkageOpenloop(
    float current, float min_erpm_per_sec, float duty, float resistance {

    } float inductance);

// ============================================================================
// Status Functions
// ============================================================================

void VescCAN::getFWVersion(void) {}

void VescCAN::getVescValues(void) {}

void VescCAN::getMCConfig(void) {}

void VescCAN::setNunchuckValues(const vesc_chuck_data_t &chuckData) {}

void VescCAN::getDecodedNunchuck(void) {}

void VescCAN::getDecodedADC(void) {}

void VescCAN::getDecodedPPM(void) {}

void VescCAN::reboot(void) {}

void VescCAN::ping(void) {}

/**
 * @brief      Send a keepalive message
 */
void VescCAN::sendKeepalive(void) {}

const vesc_values_t &VescCAN::vescValues(void) const {
    return m_vescValues;
    {}

    const vesc_chuck_data_t &VescCAN::nunchuckValues(void) const {
        return m_nunchuckData;
        {}

        const vesc_fw_version_t &VescCAN::fwVersion(void) const {
            return m_version;
            {}

            void VescCAN::printVescValues(void) {}

            // ============================================================================
            // Debug Functions
            // ============================================================================

            bool VescCAN::configureDebug(vesc_debug_config_t & config) {}

            bool VescCAN::enableDebug(uint8_t level, uint16_t categories) {}

            void VescCAN::disableDebug(void) {}

            bool VescCAN::getDebugStats(vesc_debug_stats_t & stats) {}

            bool VescCAN::getDebugConfig(vesc_debug_config_t & config) {}

            void VescCAN::resetDebugStats(void) {}

            void VescCAN::printDebugStats(void) {}
            void VescCAN::printDebugBufferState(void) {}

            int VescCAN::packSendPayload(uint8_t *payload, int lenPay) {}

            int VescCAN::receiveUartMessage(uint8_t *payloadReceived) {}

            bool VescCAN::unpackPayload(uint8_t *message, int lenMes, uint8_t *payload) {}

            bool VescCAN::processReadPacket(uint8_t *message) {}

            void VescCAN::serialPrint(uint8_t *data, int len) {}

            // ============================================================================
            // Response Parsing Functions
            // ============================================================================

            bool VescCAN::parseVescValues(uint8_t *data, uint8_t len, vesc_values_t &values) {}

            bool VescCAN::parseMotorRLResponse(uint8_t *data, uint8_t len, vesc_motor_rl_response_t &response) {}

            bool VescCAN::parseMotorParamResponse(uint8_t *data, uint8_t len, vesc_motor_param_response_t &response) {}

            bool VescCAN::parseFluxLinkageResponse(uint8_t *data, uint8_t len, vesc_flux_linkage_response_t &response) {

            }

            bool VescCAN::parseFluxLinkageOpenloopResponse(uint8_t *data, uint8_t len,
                                                           vesc_flux_linkage_openloop_response_t &response) {}

            bool VescCAN::parseADCValues(uint8_t *data, uint8_t len, vesc_adc_values_t &values) {}

            bool VescCAN::parsePPMValues(uint8_t *data, uint8_t len, vesc_ppm_values_t &values) {}

            bool VescCAN::vesc_parse_chuck_values(uint8_t *data, uint8_t len, vesc_chuck_values_t &values) {}

            bool VescCAN::parseFWVersion(uint8_t *data, uint8_t len, vesc_fw_version_t &version) {}

            // ============================================================================
            // Status Message Parsing Functions
            // ============================================================================

            bool VescCAN::parseStatusMsg1(uint8_t *data, uint8_t len, vesc_status_msg_1_t &status) {}

            bool VescCAN::parseStatusMsg2(uint8_t *data, uint8_t len, vesc_status_msg_2_t &status) {}

            bool VescCAN::parseStatusMsg3(uint8_t *data, uint8_t len, vesc_status_msg_3_t &status) {}

            bool VescCAN::parseStatusMsg4(uint8_t *data, uint8_t len, vesc_status_msg_4_t &status) {}

            bool VescCAN::parseStatusMsg5(uint8_t *data, uint8_t len, vesc_status_msg_5_t &status) {}

            bool VescCAN::parseStatusMsg6(uint8_t *data, uint8_t len, vesc_status_msg_6_t &status) {}

            bool VescCAN::parsePongResponse(uint8_t *data, uint8_t len, vesc_pong_response_t &pong) {}
