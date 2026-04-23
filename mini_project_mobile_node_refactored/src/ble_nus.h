/*
 * ble_nus.h
 * Nordic UART Service (NUS) communication interface.
 */
#ifndef BLE_NUS_H
#define BLE_NUS_H

/**
 * @brief Initialize NUS service, register callbacks, and start advertising.
 * @return 0 on success, or negative error code.
 */
int ble_nus_init(void);

#endif /* BLE_NUS_H */