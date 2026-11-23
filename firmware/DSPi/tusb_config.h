/*
 * TinyUSB configuration for DSPi (Phase 1: audio only, until verified working)
 *
 * We're not enabling TinyUSB's integrated UAC driver (CFG_TUD_AUDIO = 0)
 * as it rejects any AC interface whose bInterfaceProtocol != UAC2.
 * Instead, DSPi registers a minimal UAC1 class driver
 * via usbd_app_driver_get_cb() — check usb_audio.c.
 */

#ifndef _TUSB_CONFIG_H_
#define _TUSB_CONFIG_H_

#ifdef __cplusplus
extern "C" {
#endif

// CFG_TUSB_MCU is defined by the SDK's tinyusb cmake per-platform.
#ifndef CFG_TUSB_MCU
#error "CFG_TUSB_MCU must be defined by the build system"
#endif

#define CFG_TUSB_OS             OPT_OS_PICO
#define CFG_TUSB_DEBUG          0

#define CFG_TUD_ENABLED         1
#define CFG_TUH_ENABLED         0

#define CFG_TUD_ENDPOINT0_SIZE  64

// usbd's per-interface and per-endpoint maps (itf2drv, ep2drv, ep_status) are
// sized to the descriptors instead of TinyUSB's default 16 (RAMDIET
// 2026-11-24: _usbd_dev 84 -> 29/23 B plus smaller tud_task loops).
// usb_descriptors.c static-asserts ITF_NUM_TOTAL and every endpoint number
// against these, because process_set_config() indexes itf2drv unchecked.
// Note TinyUSB's own spelling: CFG_TUD_ENDPPOINT_MAX.
#ifdef DSPI_LOOPBACK
#define DSPI_TUD_ITF_BASE 5
#else
#define DSPI_TUD_ITF_BASE 3
#endif
#ifdef DSPI_USB_MIDI
#define CFG_TUD_INTERFACE_MAX   (DSPI_TUD_ITF_BASE + 2)
#define CFG_TUD_ENDPPOINT_MAX   5
#else
#define CFG_TUD_INTERFACE_MAX   DSPI_TUD_ITF_BASE
#define CFG_TUD_ENDPPOINT_MAX   4
#endif

// No built-in classes are used in Phase 1.
// The UAC1 audio function is handled by a custom class driver registered via
// usbd_app_driver_get_cb() (see usb_audio.c).
#define CFG_TUD_AUDIO           0
#define CFG_TUD_CDC             0
#define CFG_TUD_MSC             0
#define CFG_TUD_HID             0
#ifdef DSPI_USB_MIDI
// USB MIDI control channel (midi_control.c): TinyUSB's built-in MIDI class
// driver serves interfaces ITF_NUM_MIDI_AC/MS; the UAC1 and vendor
// interfaces stay on the custom driver above.  FIFO sizes are bytes
// (4 bytes per USB-MIDI event packet).  Both directions are flow-controlled,
// so the FIFOs do not bound any SysEx frame: TinyUSB re-arms the OUT endpoint
// only while >= CFG_TUD_MIDI_EP_BUFSIZE bytes are free (RX must be >= 64),
// and midi_control's tx pump keeps a refused packet for the next poll.  One
// 64-byte IN transfer is armed per tud_task pass, so a FIFO above 2 x 64
// buys no throughput.  Were 256 / 512 (RAMDIET 2026-11-24: -512 B .bss).
#define CFG_TUD_MIDI            1
#define CFG_TUD_MIDI_RX_BUFSIZE 128
#define CFG_TUD_MIDI_TX_BUFSIZE 128
#define CFG_TUD_MIDI_EP_BUFSIZE 64
#else
#define CFG_TUD_MIDI            0
#endif
#define CFG_TUD_VENDOR          0
#define CFG_TUD_DFU_RUNTIME     0
#define CFG_TUD_ECM_RNDIS       0
#define CFG_TUD_NCM             0
#define CFG_TUD_BTH             0

#ifdef __cplusplus
}
#endif

#endif /* _TUSB_CONFIG_H_ */
