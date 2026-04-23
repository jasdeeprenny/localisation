/*
 * ble_scan.h
 * BLE Scanning and RSSI aggregation interface.
 */
#ifndef BLE_SCAN_H
#define BLE_SCAN_H

/**
 * @brief Initialize the BLE scan parameters and start the scanner.
 * @return 0 on success, or negative error code.
 */
int ble_scan_init(void);

#endif /* BLE_SCAN_H */