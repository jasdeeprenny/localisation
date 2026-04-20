#include <zephyr/kernel.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/sys/printk.h>

#include "beacon.h"

#define SLEEP_TIME_MS   1000

void communications_thread(void *p1, void *p2, void *p3) 
{
    struct beacon_data beacon;

    while(1) {
        k_msgq_get(&beacon_msgq, &beacon, K_FOREVER);
        
        printk("QUEUE: major=%u minor=%u rssi=%d rssi_1m=%d\n",
               beacon.major, beacon.minor, beacon.rssi, beacon.rssi_1m);

        // send via NUS
    }
}