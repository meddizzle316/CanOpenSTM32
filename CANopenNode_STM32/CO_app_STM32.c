/*
 * CANopen main program file.
 *
 * This file is a template for other microcontrollers.
 *
 * @file        main_generic.c
 * @author      Hamed Jafarzadeh 	2022
 * 				Janez Paternoster	2021
 * @copyright   2021 Janez Paternoster
 *
 * This file is part of CANopenNode, an opensource CANopen Stack.
 * Project home page is <https://github.com/CANopenNode/CANopenNode>.
 * For more information on CANopen see <http://www.can-cia.org/>.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
#include "CO_app_STM32.h"
#include "CANopen.h"
#include "main.h"
#include <stdio.h>
#include <inttypes.h>

#include "CO_storageBlank.h"
// #include "OD.h"
#include "../SEGGER_RTT/SEGGER_RTT.h"




// CANopenNodeSTM32*
//     canopenNodeSTM32; // It will be set by canopen_app_init and will be used across app to get access to CANOpen objects

/* Printf function of CanOpen app */


#define log_printf(macropar_message, ...) SEGGER_RTT_printf(0, macropar_message, ##__VA_ARGS__)
// #define log_printf(macropar_message, ...) printf(macropar_message, ##__VA_ARGS__)
//   SEGGER_RTT_printf(0, "Hello from STM32H745 CM4!\r\n");

/* default values for CO_CANopenInit() */
#define NMT_CONTROL                                                                                                    \
    CO_NMT_STARTUP_TO_OPERATIONAL                                                                                      \
    | CO_NMT_ERR_ON_ERR_REG | CO_ERR_REG_GENERIC_ERR | CO_ERR_REG_COMMUNICATION
#define FIRST_HB_TIME        500
#define SDO_SRV_TIMEOUT_TIME 1000
#define SDO_CLI_TIMEOUT_TIME 500
#define SDO_CLI_BLOCK        false
#define OD_STATUS_BITS       NULL

/* Global variables and objects */


// Global variables
// uint32_t time_old, time_current;
// CO_ReturnError_t err;

/* This function will basically setup the CANopen node */
int
canopen_app_init(CANopenNodeSTM32* node) {

    CO_t* CO = NULL; /* CANopen object */
    CO_ReturnError_t err;
    // // Keep a copy global reference of canOpenSTM32 Object
    // canopenNodeSTM32 = _canopenNodeSTM32;

#if (CO_CONFIG_STORAGE) & CO_CONFIG_STORAGE_ENABLE
    // static CO_storage_t storage;
    node->storageEntry = (CO_storage_entry_t){
        .addr = node->persistCommAddr, 
        .len = node->persistCommSize, 
        .subIndexOD = 2, 
        .attr = CO_storage_cmd | CO_storage_restore, 
        .addrNV = NULL
    };
    // static CO_storage_entry_t storageEntries[] = {{.addr = &OD_PERSIST_COMM,
    //                                                .len = sizeof(OD_PERSIST_COMM),
    //                                                .subIndexOD = 2,
    //                                                .attr = CO_storage_cmd | CO_storage_restore,
    //                                                .addrNV = NULL}};
    // uint8_t storageEntriesCount = sizeof(storageEntries) / sizeof(storageEntries[0]);
    // uint32_t storageInitError = 0;
#endif

    /* Allocate memory */
    CO_config_t* config_ptr = node->coConfig;
// #ifdef CO_MULTIPLE_OD
//     /* example usage of CO_MULTIPLE_OD (but still single OD here) */
//     // CO_config_t co_config = {0};
//     // OD_INIT_CONFIG(co_config); /* helper macro from OD.h */
//     // co_config.CNT_LEDS = 1;
//     // co_config.CNT_LSS_SLV = 1;
//     // config_ptr = &co_config;
  
// #endif /* CO_MULTIPLE_OD */

    uint32_t heapMemoryUsed;
    CO = CO_new(config_ptr, &heapMemoryUsed);
    if (CO == NULL) {
        log_printf("Error: Can't allocate memory\n");
        return 1;
    } else {
        log_printf("Allocated %" PRIu32 " bytes for CANopen objects\n", heapMemoryUsed);
    }

    node->canOpenStack = CO;

#if (CO_CONFIG_STORAGE) & CO_CONFIG_STORAGE_ENABLE
    // err = CO_storageBlank_init(&storage, CO->CANmodule, OD_ENTRY_H1010_storeParameters,
    //                            OD_ENTRY_H1011_restoreDefaultParameters, storageEntries, storageEntriesCount,
    //                            &node->storageInitError);
    err = CO_storageBlank_init(&node->storage, CO->CANmodule, OD_find(node->OD, 0x1010),    
                               OD_find(node->OD, 0x1011), &node->storageEntry, 1,
                               &node->storageInitError);

    if (err != CO_ERROR_NO && err != CO_ERROR_DATA_CORRUPT) {
        log_printf("Error: Storage %d\n", node->storageInitError);
        return 2;
    }
#endif

    canopen_app_resetCommunication(node);
    return 0;
}

int
canopen_app_resetCommunication(CANopenNodeSTM32* node) {
    /* CANopen communication reset - initialize CANopen objects *******************/
    CO_ReturnError_t err;
    log_printf("CANopenNode - Reset communication...\n");

    /* Wait rt_thread. */
    node->canOpenStack->CANmodule->CANnormal = false;

    /* Enter CAN configuration. */
    CO_CANsetConfigurationMode((void*)node);
    CO_CANmodule_disable(node->canOpenStack->CANmodule);

    /* initialize CANopen */
    err = CO_CANinit(node->canOpenStack, node, 0); // Bitrate for STM32 microcontroller is being set in MXCube Settings
    if (err != CO_ERROR_NO) {
        log_printf("Error: CAN initialization failed: %d\n", err);
        return 1;
    }

    // CO_LSS_address_t lssAddress = {.identity = {.vendorID = OD_PERSIST_COMM.x1018_identity.vendor_ID,
    //                                             .productCode = OD_PERSIST_COMM.x1018_identity.productCode,
    //                                             .revisionNumber = OD_PERSIST_COMM.x1018_identity.revisionNumber,
    //                                             .serialNumber = OD_PERSIST_COMM.x1018_identity.serialNumber}};

    // if the config provided indicates the node is an LSS slave, then initialize LSS slave with the identity information from OD 0x1018
    if (node->canOpenStack->config->CNT_LSS_SLV == 1U){
        CO_LSS_address_t lssAddress = {0};
        OD_entry_t* identEntry = OD_find(node->OD, 0x1018);
        if (identEntry != NULL) {
            OD_get_u32(identEntry, 0x01, &lssAddress.identity.vendorID,       true);
            OD_get_u32(identEntry, 0x02, &lssAddress.identity.productCode,    true);
            OD_get_u32(identEntry, 0x03, &lssAddress.identity.revisionNumber, true);
            OD_get_u32(identEntry, 0x04, &lssAddress.identity.serialNumber,   true);
        }

        err = CO_LSSinit(node->canOpenStack, &lssAddress, &node->desiredNodeID, &node->baudrate);
        // err = CO_LSSinit(node->canOpenStack, &lssAddress, &node->desiredNodeID, &node->baudrate);
        if (err != CO_ERROR_NO) {
            log_printf("Error: LSS slave initialization failed: %d\n", err);
            return 2;
        }
    }
    node->activeNodeID = node->desiredNodeID;
    uint32_t errInfo = 0;

    err = CO_CANopenInit(node->canOpenStack,  /* CANopen object */
                         NULL,                 /* alternate NMT */
                         NULL,                 /* alternate em */
                         node->OD,             /* Object dictionary */
                         OD_STATUS_BITS,       /* Optional OD_statusBits */
                         NMT_CONTROL,          /* CO_NMT_control_t */
                         FIRST_HB_TIME,        /* firstHBTime_ms */
                         SDO_SRV_TIMEOUT_TIME, /* SDOserverTimeoutTime_ms */
                         SDO_CLI_TIMEOUT_TIME, /* SDOclientTimeoutTime_ms */
                         SDO_CLI_BLOCK,        /* SDOclientBlockTransfer */
                         node->activeNodeID, &errInfo);
    if (err != CO_ERROR_NO && err != CO_ERROR_NODE_ID_UNCONFIGURED_LSS) {
        if (err == CO_ERROR_OD_PARAMETERS) {
            log_printf("Error: Object Dictionary entry 0x%" PRIx32 "\n", errInfo);
        } else {
            log_printf("Error: CANopen initialization failed: %d\n", err);
        }
        return 3;
    }

    err = CO_CANopenInitPDO(node->canOpenStack, node->canOpenStack->em, node->OD, node->activeNodeID, &errInfo);
    if (err != CO_ERROR_NO && err != CO_ERROR_NODE_ID_UNCONFIGURED_LSS) {
        if (err == CO_ERROR_OD_PARAMETERS) {
            log_printf("Error: Object Dictionary entry 0x%" PRIx32 "\n", errInfo);
        } else {
            log_printf("Error: PDO initialization failed: %d\n", err);
        }
        return 4;
    }

    /* Configure Timer interrupt function for execution every 1 millisecond */
    HAL_TIM_Base_Start_IT(node->timerHandle); //1ms interrupt

    /* Configure CAN transmit and receive interrupt */

    /* Configure CANopen callbacks, etc */
    if (!node->canOpenStack->nodeIdUnconfigured) {

#if (CO_CONFIG_STORAGE) & CO_CONFIG_STORAGE_ENABLE
        if (node->storageInitError != 0) {
            CO_errorReport(node->canOpenStack->em, CO_EM_NON_VOLATILE_MEMORY, CO_EMC_HARDWARE, node->storageInitError);
        }
#endif
    } else {
        log_printf("CANopenNode - Node-id not initialized\n");
    }

    /* start CAN */
    CO_CANsetNormalMode(node->canOpenStack->CANmodule);

    log_printf("CANopenNode - Running...\n");
    fflush(stdout);
    node->time_old = node->time_current = HAL_GetTick();
    return 0;
}

void
canopen_app_process(CANopenNodeSTM32* node) {
    /* loop for normal program execution ******************************************/
    /* get time difference since last function call */
    node->time_current = HAL_GetTick();

    if ((node->time_current - node->time_old) > 0) { // Make sure more than 1ms elapsed
        /* CANopen process */
        CO_NMT_reset_cmd_t reset_status;
        uint32_t timeDifference_us = (node->time_current - node->time_old) * 1000;
        node->time_old = node->time_current;
        reset_status = CO_process(node->canOpenStack, false, timeDifference_us, NULL);
        node->outStatusLEDRed = CO_LED_RED(node->canOpenStack->LEDs, CO_LED_CANopen);
        node->outStatusLEDGreen = CO_LED_GREEN(node->canOpenStack->LEDs, CO_LED_CANopen);

        if (reset_status == CO_RESET_COMM) {
            /* delete objects from memory */
        	HAL_TIM_Base_Stop_IT(node->timerHandle);
            CO_CANsetConfigurationMode((void*)node);
            CO_delete(node->canOpenStack);
            log_printf("CANopenNode Reset Communication request\n");
            canopen_app_init(node); // Reset Communication routine
        } else if (reset_status == CO_RESET_APP) {
            log_printf("CANopenNode Device Reset (reset_status=%d)\n", reset_status);
            HAL_Delay(10); // let RTT flush before reset
            HAL_NVIC_SystemReset(); // Reset the STM32 Microcontroller
        }
    }
}

/* Thread function executes in constant intervals, this function can be called from FreeRTOS tasks or Timers ********/
void
canopen_app_interrupt(CANopenNodeSTM32* node) {
    CO_LOCK_OD(node->canOpenStack->CANmodule);
    if (!node->canOpenStack->nodeIdUnconfigured && node->canOpenStack->CANmodule->CANnormal) {
        bool_t syncWas = false;
        /* get time difference since last function call */
        uint32_t timeDifference_us = 1000; // 1ms second

#if (CO_CONFIG_SYNC) & CO_CONFIG_SYNC_ENABLE
        syncWas = CO_process_SYNC(node->canOpenStack, timeDifference_us, NULL);
#endif
#if (CO_CONFIG_PDO) & CO_CONFIG_RPDO_ENABLE
        CO_process_RPDO(node->canOpenStack, syncWas, timeDifference_us, NULL);
#endif
#if (CO_CONFIG_PDO) & CO_CONFIG_TPDO_ENABLE
        CO_process_TPDO(node->canOpenStack, syncWas, timeDifference_us, NULL);
#endif

        /* Further I/O or nonblocking application code may go here. */
    }
    CO_UNLOCK_OD(node->canOpenStack->CANmodule);
}


