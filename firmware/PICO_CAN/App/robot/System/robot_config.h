#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H
#include <stdint.h>
/* CAN2 carries IDs 1..7, CAN3 carries IDs 8..14 in both robot builds. */
#define ROBOT_MOTORS_PER_BUS 7
#define ROBOT_MOTOR_BUSES 2
#define ROBOT_MOTOR_COUNT (ROBOT_MOTOR_BUSES * ROBOT_MOTORS_PER_BUS)
#define ROBOT_CAN2_MASK ((1U << ROBOT_MOTORS_PER_BUS) - 1U)
#define ROBOT_ALL_MASK ((1U << ROBOT_MOTOR_COUNT) - 1U)
#define ROBOT_HOST_ID 0xFDU
#define ROBOT_POWER_ID 0xAAU
#define ROBOT_CAN1_BITRATE 500000U
#define ROBOT_MOTOR_BITRATE 1000000U
/* Fixed running rates. The 1 ms RTOS tick remains independent of wire rates. */
#define ROBOT_CONTROL_HZ 300U
#define ROBOT_HOST_FEEDBACK_HZ 300U
#define ROBOT_IDLE_POLL_MS 5U
/* Leave handshake and late-reply recovery timing independent of control Hz. */
#define ROBOT_REPLY_WAIT_MS 10U
#define ROBOT_BUS_MAX_IN_FLIGHT 3
#define ROBOT_COMMAND_LEASE_MS 100U
#define ROBOT_FEEDBACK_TIMEOUT_MS 100U
#define ROBOT_HANDSHAKE_MS 300U
#define ROBOT_MAX_ESTIMATED_EFFORT_NM 2.0f
/* Manual 0x7028: 20000 units/s. 4000 = 200 ms; written/read back before enable.
 */
#define ROBOT_DEVICE_WATCHDOG 4000U
#endif
