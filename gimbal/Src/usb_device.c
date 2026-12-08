/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : usb_device.c
  * @version        : v1.0_Cube
  * @brief          : This file implements the USB Device
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2023 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/

#include "usb_device.h"
#include "usbd_core.h"
#include "usbd_desc.h"
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* USER CODE BEGIN PV */
/* Private variables ---------------------------------------------------------*/

/* USER CODE END PV */

/* USER CODE BEGIN PFP */
/* Private function prototypes -----------------------------------------------*/

/* USER CODE END PFP */

/* USB Device Core handle declaration. */
USBD_HandleTypeDef hUsbDeviceFS;
extern PCD_HandleTypeDef hpcd_USB_OTG_FS;

/*
 * -- Insert your variables declaration here --
 */
/* USER CODE BEGIN 0 */
volatile uint32_t dbg_usb_recovery_count;
volatile uint32_t dbg_usb_recovery_failure_count;
volatile uint8_t dbg_usb_device_state;

/* USER CODE END 0 */

/*
 * -- Insert your external function declaration here --
 */
/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/**
  * Init USB device Library, add supported class and start the library
  * @retval None
  */
void MX_USB_DEVICE_Init(void)
{
  /* USER CODE BEGIN USB_DEVICE_Init_PreTreatment */

  /* USER CODE END USB_DEVICE_Init_PreTreatment */

  /* Init Device Library, add supported class and start the library. */
  if (USBD_Init(&hUsbDeviceFS, &FS_Desc, DEVICE_FS) != USBD_OK)
  {
    dbg_usb_recovery_failure_count++;
    return;
  }
  if (USBD_RegisterClass(&hUsbDeviceFS, &USBD_CDC) != USBD_OK)
  {
    dbg_usb_recovery_failure_count++;
    return;
  }
  if (USBD_CDC_RegisterInterface(&hUsbDeviceFS, &USBD_Interface_fops_FS) != USBD_OK)
  {
    dbg_usb_recovery_failure_count++;
    return;
  }
  /* A debugger reset is not a physical USB disconnect.  Hold the pull-up
   * disconnected before starting the stack so the host sees one clean new
   * device edge, rather than briefly seeing a stale pre-reset CDC instance. */
  HAL_PCD_DevDisconnect(&hpcd_USB_OTG_FS);
  HAL_Delay(25U);
  if (USBD_Start(&hUsbDeviceFS) != USBD_OK)
  {
    dbg_usb_recovery_failure_count++;
    return;
  }
  HAL_PCD_DevConnect(&hpcd_USB_OTG_FS);

  /* USER CODE BEGIN USB_DEVICE_Init_PostTreatment */

  /* USER CODE END USB_DEVICE_Init_PostTreatment */
}

void USB_DEVICE_RecoveryService100ms(void)
{
  static uint32_t last_check_ms;
  static uint32_t unconfigured_since_ms;
  static uint32_t restart_after_ms;
  static uint8_t restarting;
  const uint32_t now = HAL_GetTick();
  if ((uint32_t)(now - last_check_ms) < 100U) return;
  last_check_ms = now;
  dbg_usb_device_state = hUsbDeviceFS.dev_state;
  if (restarting) {
    if ((int32_t)(now - restart_after_ms) < 0) return;
    /* USBD_Stop/Start only resets the class state.  Recreate the PCD as well:
     * after a failed descriptor exchange the OTG core may stay wedged while
     * the host repeatedly reports -32/-71 until the whole MCU is reset. */
    if (USBD_Init(&hUsbDeviceFS, &FS_Desc, DEVICE_FS) == USBD_OK &&
        USBD_RegisterClass(&hUsbDeviceFS, &USBD_CDC) == USBD_OK &&
        USBD_CDC_RegisterInterface(&hUsbDeviceFS,
                                   &USBD_Interface_fops_FS) == USBD_OK &&
        USBD_Start(&hUsbDeviceFS) == USBD_OK) {
      HAL_PCD_DevConnect(&hpcd_USB_OTG_FS);
      dbg_usb_recovery_count++;
    } else {
      dbg_usb_recovery_failure_count++;
      (void)USBD_DeInit(&hUsbDeviceFS);
    }
    restarting = 0U;
    unconfigured_since_ms = now;
    return;
  }
  if (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED) {
    unconfigured_since_ms = 0U;
    return;
  }
  if (unconfigured_since_ms == 0U) unconfigured_since_ms = now;
  if ((uint32_t)(now - unconfigured_since_ms) < 3000U) return;
  unconfigured_since_ms = now;
  HAL_PCD_DevDisconnect(&hpcd_USB_OTG_FS);
  (void)USBD_DeInit(&hUsbDeviceFS);
  restart_after_ms = now + 100U;
  restarting = 1U;
}

/**
  * @}
  */

/**
  * @}
  */

