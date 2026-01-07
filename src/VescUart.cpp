#include "VescUart.h"
#include "buffer.h"
#include "crc.h"
#include <Arduino.h>
VescUart::VescUart(uint32_t timeout_ms, uint8_t fwdCanId) : _TIMEOUT(timeout_ms), fwdCanId(fwdCanId) {
    nunchuck.valueX = 127;
    nunchuck.valueY = 127;
    nunchuck.lowerButton = false;
    nunchuck.upperButton = false;
}

void VescUart::setSerialPort(Stream* port) { serialPort = port; }

void VescUart::setDebugPort(Stream* port) { debugPort = port; }

void VescUart::enableCanForwarding(uint8_t fwdCanId) { this->fwdCanId = fwdCanId; }

void VescUart::disableCanForwarding() { fwdCanId = 0; }

int VescUart::receiveUartMessage(uint8_t* payloadReceived) {

    // Messages <= 255 starts with "2", 2nd byte is length
    // Messages > 255 starts with "3" 2nd and 3rd byte is length combined with 1st >>8 and then &0xFF

    // Makes no sense to run this function if no serialPort is defined.
    if (serialPort == NULL) return -1;

    uint16_t counter = 0;
    uint16_t endMessage = 256;
    bool messageRead = false;
    uint8_t messageReceived[256];
    uint16_t lenPayload = 0;
    bool isLargePayload = false;

    uint32_t timeout = millis() + _TIMEOUT; // Defining the timestamp for timeout (100ms before timeout)

    while (millis() < timeout && messageRead == false) {
        while (serialPort->available()) {

            messageReceived[counter++] = serialPort->read();

            if (counter == 1) {
                switch (messageReceived[0]) {
                case 2:
                    isLargePayload = true;
                    break;
                case 3:
                    isLargePayload = false;
                    break;
                default:
                    if (debugPort != NULL) {
                        debugPort->println("Invalid start bit");
                    }
                }
            } else if (!isLargePayload && counter == 2) {
                endMessage = messageReceived[1] + 5; // Payload size + 2 for size + 3 for SRC and End.
                lenPayload = messageReceived[1];
            } else if (isLargePayload && counter == 3) {
                int32_t index = 1;
                lenPayload = buffer_get_uint16(messageReceived, &index);
                endMessage = messageReceived[1] + 6; // Payload size + 3 for size + 3 for SRC and End.
            }

            if (counter >= sizeof(messageReceived)) {
                if (debugPort != NULL) {
                    debugPort->println("Exceeded size of buffer!");
                }
                break;
            }

            if (counter == endMessage) {
                if (messageReceived[endMessage - 1] == 3) {
                    messageReceived[endMessage] = 0;
                    if (debugPort != NULL) {
                        debugPort->println("End of message reached!");
                    }
                    messageRead = true;
                } else {
                    if (debugPort != NULL) {
                        debugPort->println("Warning: invalid end bit");
                    }
                }
                break; // Exit if end of message is reached, even if there is still more data in the buffer.
            }
        }
    }
    if (messageRead == false && debugPort != NULL) {
        debugPort->println("Timeout");
    }

    bool unpacked = false;

    if (messageRead) {
        unpacked = unpackPayload(messageReceived, endMessage, payloadReceived);
    }

    if (unpacked) {
        // Message was read
        return lenPayload;
    } else {
        // No Message Read
        return 0;
    }
}

bool VescUart::unpackPayload(uint8_t* message, int lenMes, uint8_t* payload) {

    uint16_t crcMessage = 0;
    uint16_t crcPayload = 0;

    // Rebuild crc:
    int32_t index = lenMes - 3;
    crcMessage = buffer_get_uint16(message, &index);

    if (debugPort != NULL) {
        debugPort->print("SRC received: ");
        debugPort->println(crcMessage);
    }

    uint16_t lenPayload = 0;
    // Extract payload:
    switch (message[0]) {
    // Small buffer
    case 2:
        lenPayload = message[1];
        memcpy(payload, &message[2], lenPayload);
        break;
    // Large buffer
    case 3:
        index = 1;
        lenPayload = buffer_get_uint16(message, &index);
        memcpy(payload, &message[3], lenPayload);
        break;
    default:
        if (debugPort != NULL) {
            debugPort->println("Invalid start bit");
        }
    }

    crcPayload = crc16(payload, lenPayload);

    if (debugPort != NULL) {
        debugPort->print("SRC calc: ");
        debugPort->println(crcPayload);
    }

    if (crcPayload == crcMessage) {
        if (debugPort != NULL) {
            debugPort->print("Received: ");
            serialPrint(message, lenMes);
            debugPort->println();

            debugPort->print("Payload :      ");
            serialPrint(payload, message[1] - 1);
            debugPort->println();
        }

        return true;
    } else {
        return false;
    }
}

int VescUart::packSendPayload(uint8_t* payload, int lenPay) {
    uint16_t crcPayload = crc16(payload, fwdCanId == 0 ? lenPay : lenPay + 2);
    int32_t count = 0;
    uint8_t messageSend[256];

    if (lenPay <= 256) {
        messageSend[count++] = 2;
        messageSend[count++] = lenPay;
    } else { // I don't think this is possible?
        messageSend[count++] = 3;
        buffer_append_uint16(messageSend, (uint16_t)lenPay, &count);
    }

    // If CAN forwarding enabled
    if (fwdCanId != 0) {
        messageSend[count++] = {COMM_FORWARD_CAN};
        messageSend[count++] = fwdCanId;
    }
    // Payload
    memcpy(messageSend + count, payload, lenPay);
    count += lenPay;
    // CRC
    buffer_append_uint16(messageSend, crcPayload, &count);
    // Stop byte
    messageSend[count++] = 3;

    if (debugPort != NULL) {
        debugPort->print("Package to send: ");
        serialPrint(messageSend, count);
    }

    // Sending package
    if (serialPort != NULL) serialPort->write(messageSend, count);

    // Returns number of send bytes
    return count;
}

bool VescUart::processReadPacket(uint8_t* message) {

    COMM_PACKET_ID packetId;
    int32_t index = 0;

    packetId = (COMM_PACKET_ID)message[0];
    message++; // Removes the packetId from the actual message (payload)

    switch (packetId) {
    case COMM_FW_VERSION: // Structure defined here:
                          // https://github.com/vedderb/bldc/blob/43c3bbaf91f5052a35b75c2ff17b5fe99fad94d1/commands.c#L164

        fw_version.major = message[index++];
        fw_version.minor = message[index++];
        return true;
    case COMM_GET_VALUES: // Structure defined here:
                          // https://github.com/vedderb/bldc/blob/43c3bbaf91f5052a35b75c2ff17b5fe99fad94d1/commands.c#L164

        data.tempMosfet = buffer_get_float16(message, 10.0, &index); // 2 bytes - mc_interface_temp_fet_filtered()
        data.tempMotor = buffer_get_float16(message, 10.0, &index);  // 2 bytes - mc_interface_temp_motor_filtered()
        data.avgMotorCurrent =
            buffer_get_float32(message, 100.0, &index); // 4 bytes - mc_interface_read_reset_avg_motor_current()
        data.avgInputCurrent =
            buffer_get_float32(message, 100.0, &index); // 4 bytes - mc_interface_read_reset_avg_input_current()
        index += 4;                                     // Skip 4 bytes - mc_interface_read_reset_avg_id()
        index += 4;                                     // Skip 4 bytes - mc_interface_read_reset_avg_iq()
        data.dutyCycleNow = buffer_get_float16(message, 1000.0, &index); // 2 bytes - mc_interface_get_duty_cycle_now()
        data.rpm = buffer_get_float32(message, 1.0, &index);             // 4 bytes - mc_interface_get_rpm()
        data.inpVoltage = buffer_get_float16(message, 10.0, &index);     // 2 bytes - GET_INPUT_VOLTAGE()
        data.ampHours = buffer_get_float32(message, 10000.0, &index);    // 4 bytes - mc_interface_get_amp_hours(false)
        data.ampHoursCharged =
            buffer_get_float32(message, 10000.0, &index); // 4 bytes - mc_interface_get_amp_hours_charged(false)
        data.wattHours = buffer_get_float32(message, 10000.0, &index); // 4 bytes - mc_interface_get_watt_hours(false)
        data.wattHoursCharged =
            buffer_get_float32(message, 10000.0, &index);    // 4 bytes - mc_interface_get_watt_hours_charged(false)
        data.tachometer = buffer_get_int32(message, &index); // 4 bytes - mc_interface_get_tachometer_value(false)
        data.tachometerAbs =
            buffer_get_int32(message, &index);        // 4 bytes - mc_interface_get_tachometer_abs_value(false)
        data.error = (mc_fault_code)message[index++]; // 1 byte  - mc_interface_get_fault()
        data.pidPos = buffer_get_float32(message, 1000000.0, &index); // 4 bytes - mc_interface_get_pid_pos_now()
        data.id = message[index++]; // 1 byte  - app_get_configuration()->controller_id

        return true;

        break;

        /* case COMM_GET_VALUES_SELECTIVE:

                uint32_t mask = 0xFFFFFFFF; */

    default:
        return false;
        break;
    }
}

bool VescUart::getFWversion(void) {

    uint8_t payload[1] = {COMM_FW_VERSION};
    packSendPayload(payload, sizeof(payload));

    uint8_t message[256];
    int messageLength = receiveUartMessage(message);
    if (messageLength > 0) {
        return processReadPacket(message);
    }
    return false;
}

bool VescUart::getVescValues(void) {

    if (debugPort != NULL) {
        debugPort->println("Command: COMM_GET_VALUES " + String(fwdCanId));
    }

    uint8_t payload[1] = {COMM_GET_VALUES};
    packSendPayload(payload, sizeof(payload));

    uint8_t message[256];
    int messageLength = receiveUartMessage(message);

    if (messageLength > 55) {
        return processReadPacket(message);
    }
    return false;
}

void VescUart::setNunchuckValues(void) {

    if (debugPort != NULL) {
        debugPort->println("Command: COMM_SET_CHUCK_DATA " + String(fwdCanId));
    }
    int32_t index = 0;
    uint8_t payload[13];

    payload[index++] = {COMM_SET_CHUCK_DATA};
    payload[index++] = nunchuck.valueX;
    payload[index++] = nunchuck.valueY;
    buffer_append_bool(payload, nunchuck.lowerButton, &index);
    buffer_append_bool(payload, nunchuck.upperButton, &index);

    // Acceleration Data. Not used, 3 in16_t's for x, y, and z
    buffer_append_int16(payload, 0, &index);
    buffer_append_int16(payload, 0, &index);
    buffer_append_int16(payload, 0, &index);

    if (debugPort != NULL) {
        debugPort->println("Nunchuck Values:");
        debugPort->print("x=");
        debugPort->print(nunchuck.valueX);
        debugPort->print(" y=");
        debugPort->print(nunchuck.valueY);
        debugPort->print(" LBTN=");
        debugPort->print(nunchuck.lowerButton);
        debugPort->print(" UBTN=");
        debugPort->println(nunchuck.upperButton);
    }

    packSendPayload(payload, sizeof(payload));
}

void VescUart::setCurrent(float current) {
    int32_t index = 0;
    uint8_t payload[5];
    payload[index++] = {COMM_SET_CURRENT};
    buffer_append_int32(payload, (int32_t)(current * 1000), &index);
    packSendPayload(payload, sizeof(payload));
}

void VescUart::setBrakeCurrent(float brakeCurrent) {
    int32_t index = 0;
    uint8_t payload[5];
    payload[index++] = {COMM_SET_CURRENT_BRAKE};
    buffer_append_int32(payload, (int32_t)(brakeCurrent * 1000), &index);
    packSendPayload(payload, sizeof(payload));
}

void VescUart::setRPM(float rpm) {
    int32_t index = 0;
    uint8_t payload[5];
    payload[index++] = {COMM_SET_RPM};
    buffer_append_int32(payload, (int32_t)(rpm), &index);
    packSendPayload(payload, sizeof(payload));
}

void VescUart::setDuty(float duty) {
    int32_t index = 0;
    uint8_t payload[5];
    payload[index++] = {COMM_SET_DUTY};
    buffer_append_int32(payload, (int32_t)(duty * 100000), &index);
    packSendPayload(payload, sizeof(payload));
}

void VescUart::sendKeepalive(void) {
    uint8_t payload[1] = {COMM_ALIVE};
    packSendPayload(payload, sizeof(payload));
}

void VescUart::serialPrint(uint8_t* data, int len) {
    if (debugPort != NULL) {
        for (int i = 0; i <= len; i++) {
            debugPort->print(data[i]);
            debugPort->print(" ");
        }
        debugPort->println("");
    }
}

void VescUart::printVescValues() {
    if (debugPort != NULL) {
        debugPort->print("avgMotorCurrent: ");
        debugPort->println(data.avgMotorCurrent);
        debugPort->print("avgInputCurrent: ");
        debugPort->println(data.avgInputCurrent);
        debugPort->print("dutyCycleNow: ");
        debugPort->println(data.dutyCycleNow);
        debugPort->print("rpm: ");
        debugPort->println(data.rpm);
        debugPort->print("inputVoltage: ");
        debugPort->println(data.inpVoltage);
        debugPort->print("ampHours: ");
        debugPort->println(data.ampHours);
        debugPort->print("ampHoursCharged: ");
        debugPort->println(data.ampHoursCharged);
        debugPort->print("wattHours: ");
        debugPort->println(data.wattHours);
        debugPort->print("wattHoursCharged: ");
        debugPort->println(data.wattHoursCharged);
        debugPort->print("tachometer: ");
        debugPort->println(data.tachometer);
        debugPort->print("tachometerAbs: ");
        debugPort->println(data.tachometerAbs);
        debugPort->print("tempMosfet: ");
        debugPort->println(data.tempMosfet);
        debugPort->print("tempMotor: ");
        debugPort->println(data.tempMotor);
        debugPort->print("error: ");
        debugPort->println(data.error);
    }
}
