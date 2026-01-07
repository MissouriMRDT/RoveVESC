// #if defined(TEENSYDUINO)

#ifndef _VESCCAN_h
#define _VESCCAN_h

#include <ACAN_T4.h>
#include <Arduino.h>

#include "buffer.h"
#include "datatypes.h"

#define VESC_RX_BUFFER_SIZE 256

class VescCAN {

    /** CAN port instance */
    ACAN_T4 *m_canPort = nullptr;

    /** the CAN id (non extended) */
    // int m_canId;
    uint8_t m_localId;  // Receiver controller ID (used in CAN ID field)
    uint8_t m_remoteId; // Sender controller ID (used in buffer protocol first byte)

    Stream *m_debugPort = nullptr; // Where to log debug info

    // Timeout - specifies how long the function will wait for the vesc to respond
    const uint32_t _TIMEOUT;

    uint8_t m_rxBuffer[VESC_RX_BUFFER_SIZE];
    int32_t m_rxBufferOffset;
    bool m_rxBufferActive;

    vesc_fw_version_t m_version;
    vesc_values_t m_vescValues;
    vesc_chuck_data_t m_nunchuckData;
    vesc_motor_rl_response_t m_motorRLResponse;                          // Motor R/L detection response
    vesc_flux_linkage_response_t m_fluxLinkageResponse;                  // Flux linkage detection response
    vesc_flux_linkage_openloop_response_t m_fluxLinkageOpenloopResponse; // Flux linkage openloop detection response

    typedef struct {
        vesc_debug_config_t config;
        vesc_debug_stats_t stats;
        bool enabled;
        time_t start_time;
    } vesc_debug_state_t;

    vesc_debug_state_t m_debugState;

public:
    /**
     * @brief      Class constructor
     */
    VescCAN(ACAN_T4 *port, uint8_t localId, uint8_t remoteId);

    // void begin();

    /**
     * @brief      Set the CAN port for uart communication
     * @param      port  - Reference to CAN port (pointer)
     */
    void setCanPort(ACAN_T4 *port) { m_canPort = port; }

    /**
     * @brief      Set the serial port for debugging
     * @param      port  - Reference to Serial port (pointer)
     */
    void setDebugPort(Stream *port) { m_debugPort = port; }

    // ============================================================================
    // Motor Control Functions
    // ============================================================================

    /**
     * @brief      Set the duty of the motor
     * @param      duty  - The desired duty (0.0-1.0)
     */
    void setDuty(float duty);

    /**
     * @brief      Set the current to drive the motor
     * @param      current  - The current to apply in Amperes
     */
    void setCurrent(float current);

    /**
     * @brief      Set the current to brake the motor
     * @param      brakeCurrent  - The current to apply in Amperes
     */
    void setBrakeCurrent(float brakeCurrent);

    /**
     * @brief      Set the handbrake current to brake the motor
     * @param      handbrakeCurrent  - The current to apply in Amperes
     */
    void setHandbrakeCurrent(float handbrakeCurrent);

    /**
     * @brief      Set the rpm of the motor
     * @param      rpm  - The desired RPM (actually eRPM = RPM * poles)
     */
    void setRPM(float rpm);

    // ============================================================================
    // Motor Detection Functions
    // ============================================================================

    /**
     * Detect motor resistance and inductance. This will make the motor make weird noises but these are expected.
     */
    void detectMotorRL(void);

    /**
     * Detect motor parameters for BLDC motors
     * @param current Detection current in Amperes
     * @param minRPM Minimum RPM for detection
     * @param lowDuty Low duty cycle for detection
     */
    void detectMotorParam(float current, float minRPM, float lowDuty);

    /**
     * Detect motor flux linkage. ATTENTION: This command will move the motor!
     * @param current Detection current in Amperes
     * @param minRPM Minimum RPM for detection
     * @param duty Duty cycle for detection
     * @param resistance Motor resistance in Ohms
     */
    void detectMotorFluxLinkage(float current, float minRPM, float duty, float resistance);

    /**
     * Detect motor flux linkage in open loop
     * @param current Detection current in Amperes
     * @param min_erpm_per_sec Minimum erpm per second for detection
     * @param duty Duty cycle for detection
     * @param resistance Motor resistance in Ohms
     * @param inductance Motor inductance in microhenryH
     */
    void detectMotorFluxLinkageOpenloop(float current, float min_erpm_per_sec, float duty, float resistance,
                                        float inductance);

    // ============================================================================
    // Status Functions
    // ============================================================================

    /**
     * @brief      Populate the firmware version variables
     */
    void getFWVersion(void);

    /**
     * @brief      Sends a command to VESC and stores the returned data
     */
    void getVescValues(void);

    void getMCConfig(void);

    /**
     * @brief      Sends values for joystick and buttons to the nunchuck app
     */
    void setNunchuckValues(const vesc_chuck_data_t &chuckData);

    void getDecodedNunchuck(void);

    void getDecodedADC(void);

    void getDecodedPPM(void);

    void reboot(void);

    void ping(void);

    /**
     * @brief      Send a keepalive message
     */
    void sendKeepalive(void);

    const vesc_values_t &vescValues(void) const { return m_vescValues; }

    const vesc_chuck_data_t &nunchuckValues(void) const { return m_nunchuckData; }

    const vesc_fw_version_t &fwVersion(void) const { return m_version; }

    /**
     * @brief      Help Function to print struct dataPackage over Serial for Debug
     */
    void printVescValues(void);

    // ============================================================================
    // Debug Functions
    // ============================================================================

    /**
     * Configure debugging
     *
     * @param config Pointer to debug configuration structure
     * @return true on success, false on failure
     */
    bool configureDebug(vesc_debug_config_t &config);

    /**
     * Enable debugging with basic configuration
     *
     * @param level Debug level (0-3)
     * @param categories Debug categories (bit flags)
     * @return true on success, false on failure
     */
    bool enableDebug(uint8_t level, uint16_t categories);

    /**
     * Disable debugging
     */
    void disableDebug(void);

    /**
     * Get debug statistics
     *
     * @param stats Pointer to statistics structure
     * @return true on success, false on failure
     */
    bool getDebugStats(vesc_debug_stats_t &stats);

    /**
     * Get current debug configuration
     *
     * @param config Pointer to debug configuration structure
     * @return true on success, false on failure
     */
    bool getDebugConfig(vesc_debug_config_t &config);

    /**
     * Reset debug statistics
     */
    void resetDebugStats(void);

    /**
     * Print debug statistics
     */
    void printDebugStats(void);
    void printDebugBufferState(void);

private:
    /**
     * @brief      Packs the payload and sends it over Serial
     *
     * @param      payload  - The payload as a unit8_t Array with length of int lenPayload
     * @param      lenPay   - Length of payload
     * @return     The number of bytes send
     */
    int packSendPayload(uint8_t *payload, int lenPay);

    /**
     * @brief      Receives the message over Serial
     *
     * @param      payloadReceived  - The received payload as a unit8_t Array
     * @return     The number of bytes receeived within the payload
     */
    int receiveUartMessage(uint8_t *payloadReceived);

    /**
     * @brief      Verifies the message (CRC-16) and extracts the payload
     *
     * @param      message  - The received UART message
     * @param      lenMes   - The lenght of the message
     * @param      payload  - The final payload ready to extract data from
     * @return     True if the process was a success
     */
    bool unpackPayload(uint8_t *message, int lenMes, uint8_t *payload);

    /**
     * @brief      Extracts the data from the received payload
     *
     * @param      message  - The payload to extract data from
     * @return     True if the process was a success
     */
    bool processReadPacket(uint8_t *message);

    /**
     * @brief      Help Function to print uint8_t array over Serial for Debug
     *
     * @param      data  - Data array to print
     * @param      len   - Lenght of the array to print
     */
    void serialPrint(uint8_t *data, int len);

    // ============================================================================
    // Response Parsing Functions
    // ============================================================================

    /**
     * Parse GET_VALUES response
     *
     * @param data Response data
     * @param len Data length
     * @param values Pointer to values structure
     * @return true on success, false on failure
     */
    bool parseVescValues(uint8_t *data, uint8_t len, vesc_values_t &values);

    /**
     * Parse motor R/L detection response
     *
     * @param data Response data
     * @param len Data length
     * @param response Pointer to response structure
     * @return true on success, false on failure
     */
    bool parseMotorRLResponse(uint8_t *data, uint8_t len, vesc_motor_rl_response_t &response);

    /**
     * Parse motor parameter detection response
     *
     * @param data Response data
     * @param len Data length
     * @param response Pointer to response structure
     * @return true on success, false on failure
     */
    bool parseMotorParamResponse(uint8_t *data, uint8_t len, vesc_motor_param_response_t &response);

    /**
     * Parse flux linkage detection response
     *
     * @param data Response data
     * @param len Data length
     * @param response Pointer to response structure
     * @return true on success, false on failure
     */
    bool parseFluxLinkageResponse(uint8_t *data, uint8_t len, vesc_flux_linkage_response_t &response);

    /**
     * Parse flux linkage detection open loop response
     *
     * @param data Response data
     * @param len Data length
     * @param response Pointer to response structure
     * @return true on success, false on failure
     */
    bool parseFluxLinkageOpenloopResponse(uint8_t *data, uint8_t len, vesc_flux_linkage_openloop_response_t &response);

    /**
     * Parse ADC values response
     *
     * @param data Response data
     * @param len Data length
     * @param values Pointer to ADC values structure
     * @return true on success, false on failure
     */
    bool parseADCValues(uint8_t *data, uint8_t len, vesc_adc_values_t &values);

    /**
     * Parse PPM values response
     *
     * @param data Response data
     * @param len Data length
     * @param values Pointer to PPM values structure
     * @return true on success, false on failure
     */
    bool parsePPMValues(uint8_t *data, uint8_t len, vesc_ppm_values_t &values);

    /**
     * Parse chuck values response
     *
     * @param data Response data
     * @param len Data length
     * @param values Pointer to chuck values structure
     * @return true on success, false on failure
     */
    bool vesc_parse_chuck_values(uint8_t *data, uint8_t len, vesc_chuck_values_t &values);

    /**
     * Parse firmware version response
     *
     * @param data Response data
     * @param len Data length
     * @param version Pointer to firmware version structure
     * @return true on success, false on failure
     */
    bool parseFWVersion(uint8_t *data, uint8_t len, vesc_fw_version_t &version);

    // ============================================================================
    // Status Message Parsing Functions
    // ============================================================================

    /**
     * Parse CAN_PACKET_STATUS (Status Message 1) response
     *
     * @param data Response data
     * @param len Data length
     * @param status Pointer to status message 1 structure
     * @return true on success, false on failure
     */
    bool parseStatusMsg1(uint8_t *data, uint8_t len, vesc_status_msg_1_t &status);

    /**
     * Parse CAN_PACKET_STATUS_2 (Status Message 2) response
     *
     * @param data Response data
     * @param len Data length
     * @param status Pointer to status message 2 structure
     * @return true on success, false on failure
     */
    bool parseStatusMsg2(uint8_t *data, uint8_t len, vesc_status_msg_2_t &status);

    /**
     * Parse CAN_PACKET_STATUS_3 (Status Message 3) response
     *
     * @param data Response data
     * @param len Data length
     * @param status Pointer to status message 3 structure
     * @return true on success, false on failure
     */
    bool parseStatusMsg3(uint8_t *data, uint8_t len, vesc_status_msg_3_t &status);

    /**
     * Parse CAN_PACKET_STATUS_4 (Status Message 4) response
     *
     * @param data Response data
     * @param len Data length
     * @param status Pointer to status message 4 structure
     * @return true on success, false on failure
     */
    bool parseStatusMsg4(uint8_t *data, uint8_t len, vesc_status_msg_4_t &status);

    /**
     * Parse CAN_PACKET_STATUS_5 (Status Message 5) response
     *
     * @param data Response data
     * @param len Data length
     * @param status Pointer to status message 5 structure
     * @return true on success, false on failure
     */
    bool parseStatusMsg5(uint8_t *data, uint8_t len, vesc_status_msg_5_t &status);

    /**
     * Parse CAN_PACKET_STATUS_6 (Status Message 6) response
     *
     * @param data Response data
     * @param len Data length
     * @param status Pointer to status message 6 structure
     * @return true on success, false on failure
     */
    bool parseStatusMsg6(uint8_t *data, uint8_t len, vesc_status_msg_6_t &status);

    /**
     * Parse CAN_PACKET_PONG response
     *
     * @param data Response data
     * @param len Data length
     * @param pong Pointer to pong response structure
     * @return true on success, false on failure
     */
    bool parsePongResponse(uint8_t *data, uint8_t len, vesc_pong_response_t &pong);

private:
    /**
     * Send CAN packet with extended ID
     */
    bool sendPacket(uint32_t id, uint8_t *data, uint8_t len);

    /**
     * Send buffer using VESC packet fragmentation protocol
     */
    void sendBuffer(uint8_t controller_id, uint8_t *data, uint32_t len);

    void processFrameAndStoreInfo(uint8_t command, uint8_t *data, uint8_t len);

    /**
     * Process received CAN frame
     */
    void processFrameInternal(uint32_t id, uint8_t *data, uint8_t len);
};

#endif // _VESCCAN_h

// #endif // TEENSYDUINO
