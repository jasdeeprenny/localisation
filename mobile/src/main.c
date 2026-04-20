#include <zephyr/kernel.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/sys/printk.h>

#include "beacon.h"

#define STACK_SIZE 1024
#define PRIORITY 5

int observer_start(void);

void communications_thread(void *p1, void *p2, void *p3);

K_MSGQ_DEFINE(beacon_msgq, sizeof(struct beacon_data), 10, 1);

K_THREAD_DEFINE(thread_id, STACK_SIZE, communications_thread, NULL, NULL, NULL, PRIORITY, 0, 0);

int main(void)
{
	int err;

	/* Initialize the Bluetooth Subsystem */
	err = bt_enable(NULL);
	if (err) {
		printk("Bluetooth init failed (err %d)\n", err);
		return 0;
	}

	(void)observer_start();

	return 0;
}