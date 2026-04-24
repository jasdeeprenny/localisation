/* 
 * Copyright (c) 2026 Simar, Jasdeep, Keagan
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Base shell file with iBeacon commands, localise mode and sniffer mode.
 */

#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <string.h>

#include "common.h"
#include "calc.h"

/* ==========================================================================
 * iBeacon Commands
 * ========================================================================== */

static int ibeacon_add(const struct shell *sh, size_t argc, char **argv) {
    /* argument validation */
    if (argc != 2) {
        shell_error(sh, "Usage: ibeacon add <A-M>");
        return -EINVAL;
    }

    if (strlen(argv[1]) != 1) {
        shell_error(sh, "Expected single-letter ibeacon ID");
        return -EINVAL;
    }

    char id = argv[1][0];

    if (id < 'A' || id > 'M') {
        shell_error(sh, "Invalid ibeacon ID: %c", id);
        return -EINVAL;
    }

    /* map arg ascii val -> list index */
    int index = id - 'A';

    k_mutex_lock(&ibeacon_state_mutex, K_FOREVER);

    /* check if we have already added this node to list */
    if (sys_dnode_is_linked(&ibeacon_nodes[index].link)) {
        shell_warn(sh, "ibeacon %c already added", id);
        k_mutex_unlock(&ibeacon_state_mutex);
        return 0;
    }

    /* add node to back of linked list */
    sys_dlist_append(&active_ibeacons, &ibeacon_nodes[index].link); // add node to back of linked list

    /* rebuild matrix A */
    build_matrix_A();
    
    k_mutex_unlock(&ibeacon_state_mutex);

    shell_print(sh, "Added ibeacon %c", id);

    return 0;
}

static int ibeacon_remove(const struct shell *sh, size_t argc, char **argv) {
    /* argument validation */
    if (argc != 2) {
        shell_error(sh, "Usage: ibeacon remove <A-M>");
        return -EINVAL;
    }

    if (strlen(argv[1]) != 1) {
        shell_error(sh, "Expected single-letter ibeacon ID");
        return -EINVAL;
    }

    char id = argv[1][0];

    if (id < 'A' || id > 'M') {
        shell_error(sh, "Invalid ibeacon ID: %c", id);
        return -EINVAL;
    }

    /* map arg ascii val -> list index */
    int index = id - 'A';

    k_mutex_lock(&ibeacon_state_mutex, K_FOREVER);
    
    /* do removing ibeacon things */
    if (sys_dnode_is_linked(&ibeacon_nodes[index].link)) {

        sys_dlist_remove(&ibeacon_nodes[index].link);

        build_matrix_A();

        shell_print(sh, "Removed ibeacon %c", id);

    } else {

        shell_print(sh, "Could not find ibeacon: %c", id);

    }
    
    k_mutex_unlock(&ibeacon_state_mutex);
    return 0;
}

static int ibeacon_view(const struct shell *sh, size_t argc, char **argv) {
    /* argument validation */
    if (argc != 2) {
        shell_error(sh, "Usage: ibeacon view <A-M> or <-a>");
        return -EINVAL;
    }

    /* single-char ID validation */
    if (strlen(argv[1]) > 2) {
        shell_error(sh, "Expected single-letter ibeacon ID or -a to view all nodes\n");
        return -EINVAL;
    }

    k_mutex_lock(&ibeacon_state_mutex, K_FOREVER);

    if (strncmp(argv[1], "-a", 2) == 0) {
        // view all nodes' details
        struct active_ibeacon_node *node;
        SYS_DLIST_FOR_EACH_CONTAINER(&active_ibeacons, node, link) {
            shell_print(sh, "BLE Name: %s", node->metadata_entry->name);
            shell_print(sh, "BLE MAC address: %s", node->metadata_entry->mac_addr);
            shell_print(sh, "BLE major number: %u", node->metadata_entry->major);
            shell_print(sh, "BLE minor number: %u", node->metadata_entry->minor);
            shell_print(sh, "Fixed x coordinate: %f", (double)node->metadata_entry->x);
            shell_print(sh, "Fixed y coordinate: %f", (double)node->metadata_entry->y);
            shell_print(sh, "Left neighbour BLE name: %s", node->metadata_entry->left_neighbour ? node->metadata_entry->left_neighbour : "NONE");
            shell_print(sh, "Right neighbour BLE name: %s", node->metadata_entry->right_neighbour ? node->metadata_entry->right_neighbour : "NONE");
            shell_print(sh, "________________________________");
        }
        k_mutex_unlock(&ibeacon_state_mutex);
        return 0;
    }

    char id = argv[1][0];

    if (id < 'A' || id > 'M') {
        shell_error(sh, "Invalid ibeacon ID: %c", id);
        k_mutex_unlock(&ibeacon_state_mutex);
        return -EINVAL;
    }

    /* map arg ascii val -> list index */
    int index = id - 'A';

    /* check if that node exists */
    if (sys_dnode_is_linked(&ibeacon_nodes[index].link)) {
        shell_print(sh, "Viewing ibeacon node %c details:", id);

        shell_print(sh, "BLE Name: %s", static_nodes[index].name);
        shell_print(sh, "BLE MAC address: %s", static_nodes[index].mac_addr);
        shell_print(sh, "BLE major number: %u", static_nodes[index].major);
        shell_print(sh, "BLE minor number: %u", static_nodes[index].minor);
        shell_print(sh, "Fixed x coordinate: %f", (double)static_nodes[index].x);
        shell_print(sh, "Fixed y coordinate: %f", (double)static_nodes[index].y);
        shell_print(sh, "Left neighbour BLE name: %s", static_nodes[index].left_neighbour ? static_nodes[index].left_neighbour : "NONE");
        shell_print(sh, "Right neighbour BLE name: %s", static_nodes[index].right_neighbour ? static_nodes[index].right_neighbour : "NONE");

    } else {
        shell_print(sh, "Could not find ibeacon: %c", id);
    }
    
    k_mutex_unlock(&ibeacon_state_mutex);
    return 0;
}

/* ibeacon shell commands */
SHELL_STATIC_SUBCMD_SET_CREATE(ibeacon_cmds,
    SHELL_CMD_ARG(add, NULL, "add an ibeacon node", ibeacon_add, 2, 0),
    SHELL_CMD_ARG(remove, NULL, "remove an ibeacon node", ibeacon_remove, 2, 0),
    SHELL_CMD_ARG(view, NULL, "view an (or all) ibeacon node/s", ibeacon_view, 2, 0),
    SHELL_SUBCMD_SET_END);
SHELL_CMD_REGISTER(ibeacon, &ibeacon_cmds, "ibeacon commands", NULL);

/* ==========================================================================
 * Base Mode Commands
 * ========================================================================== */

static int base_mode_cmds(const struct shell *sh, size_t argc, char **argv) {
    if (argc != 2) {
        shell_error(sh, "Usage: base <sniff|localise|idle>");
        return -EINVAL;
    }

    if (strcmp(argv[1], "sniff") == 0) {
        shell_print(sh, "Switching to sniffer mode...");

        /* Take the localise semaphore to stop the localise thread, then wake
         * the sniffer thread. K_NO_WAIT so the shell doesn't block if localise
         * is already inactive (sem already at 0). */
        k_sem_take(&localise_mode_sem, K_NO_WAIT);
        k_sem_give(&sniffer_mode_sem);

    } else if (strcmp(argv[1], "localise") == 0) {
        shell_print(sh, "Switching to localise mode...");

        /* Take the sniffer semaphore to stop the sniffer thread, then wake
         * the localise thread. K_NO_WAIT so the shell doesn't block if sniff
         * is already inactive (sem already at 0). */
        k_sem_take(&sniffer_mode_sem, K_NO_WAIT);
        k_sem_give(&localise_mode_sem);

    } else if (strcmp(argv[1], "idle") == 0) {
        shell_print(sh, "Switching to idle mode...");

        /*
         * Stop both running modes.
         * This prevents sniffer/localise threads from printing
         */
        k_sem_take(&sniffer_mode_sem, K_NO_WAIT);
        k_sem_take(&localise_mode_sem, K_NO_WAIT);

    } else {
        shell_error(sh, "Invalid mode. Usage: base <sniff|localise|idle>");
        return -EINVAL;
    }

    return 0;
}

/* base shell commands */
SHELL_CMD_ARG_REGISTER(base, NULL, "base commands. Usage: base <sniff|localise>",
                        base_mode_cmds, 2, 0);