/**
 * @file BNO08xRptSignificantMotion.cpp
 * @author Myles Parfeniuk
 */

#include "BNO08xRptSignificantMotion.hpp"

/**
 * @brief Updates significant motion detector data from decoded sensor event.
 *
 * @param sensor_val The sh2_SensorValue_t struct used in sh2_decodeSensorEvent() call.
 *
 * @return void, nothing to return
 */
void BNO08xRptSignificantMotion::update_data(sh2_SensorValue_t* sensor_val)
{
    lock_user_data();
    data = sensor_val->un.sigMotion;
    data.accuracy = static_cast<BNO08xAccuracy>(sensor_val->status);
    unlock_user_data();

    if (is_enabled())
        signal_data_available();
}

/**
 * @brief Enables significant motion detector reports (one-shot sensor; disables itself after firing).
 *
 * @param time_between_reports The period/interval of the report in microseconds.
 * @param sensor_cfg Sensor special configuration (optional, see
 * BNO08xPrivateTypes::default_sensor_cfg for defaults).
 *
 * @return True if report was successfully enabled.
 */
bool BNO08xRptSignificantMotion::enable(uint32_t time_between_reports, sh2_SensorConfig_t sensor_cfg)
{
    sensor_cfg.changeSensitivityEnabled = true;
    sensor_cfg.changeSensitivity = 0U;

    return BNO08xRpt::rpt_enable(time_between_reports, sensor_cfg);
}

/**
 * @brief Grabs most recent significant motion detector data.
 *
 * @return Struct containing requested data.
 */
bno08x_significant_motion_t BNO08xRptSignificantMotion::get()
{
    lock_user_data();
    bno08x_significant_motion_t rqdata = data;
    unlock_user_data();
    return rqdata;
}
