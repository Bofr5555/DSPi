PROJECT(DSPi)

add_compile_options(-fcommon)
add_compile_options(-O2)
# Nothing reads errno.  With math-errno on, GCC follows every inlined vsqrt.f32
# with a call to newlib's sqrtf for the x < 0 EDOM case, which drags in
# __errno, _impure_data (320 B .data) and the stdio __sf table (312 B .bss)
# on RP2350 (upmix.c, subharm.c; RAMDIET 2026-11-24).  check_ram_placement.py
# fails if either symbol reappears.
add_compile_options(-fno-math-errno)

# Use -O3 for DSP-critical files
set_source_files_properties(
    usb_audio.c vendor_commands.c audio_pipeline.c crossfeed.c loudness.c psybass.c leveller.c crossover.c spdif_input.c i2s_input.c input_servo.c lg_sound_sync.c dac_hw_mute.c siggen.c upmix.c adat_output.c adat_input.c
    PROPERTIES COMPILE_FLAGS "-O3"
)

# dsp_pipeline.c is the only TU emitting the EQ kernels (inlined into
# dsp_cascade_block). -ffp-contract=off is a measured 14-24% win there; M33
# VFMA occupies the FPU ~2-2.5 cycles vs 1 for VMUL/VADD. subharm.c gets the
# same flag on a static estimate (~9% fewer cycles, 25 -> 4 VMOVs); confirm on
# the CPU meter. tube.c gets it on the same static-estimate basis (its shaper
# is the same shape of short multiply-add chain); confirm on the CPU meter.
# See "FP contraction" in Documentation/current_architecture.md.
set_source_files_properties(
    dsp_pipeline.c subharm.c tube.c
    PROPERTIES COMPILE_FLAGS "-O3 -ffp-contract=off"
)

add_executable(DSPi
    adat_input.c
    adat_input.h
    alink_input.c
    alink_input.h
    adat_output.c
    adat_output.h
    audio_input.c
    audio_input.h
    audio_clock_div.h
    audio_pipeline.c
    audio_pipeline.h
    bg_job.c
    bg_job.h
    bulk_params.c
    bulk_params.h
    config.h
    control_surfaces.c
    control_surfaces.h
    control_surfaces_display.c
    control_surfaces_display.h
    control_surfaces_ir.c
    control_surfaces_ir.h
    control_surfaces_nouns.c
    clock_diag.c
    crossfeed.c
    crossfeed.h
    crossover.c
    crossover.h
    dac_hw_mute.c
    dac_hw_mute.h
    dcp_inline.h
    dsp_biquad.h
    dsp_pipeline.c
    dsp_pipeline.h
    dsp_svf.h
    flash_clkdiv.c
    flash_clkdiv.h
    flash_storage.c
    flash_storage.h
    i2c_control.c
    i2c_control.h
    i2s_input.c
    i2s_input.h
    input_servo.c
    input_servo.h
    input_source_names.c
    input_source_names.h
    leveller.c
    leveller.h
    lg_sound_sync.c
    lg_sound_sync.h
    loudness.c
    loudness.h
    main.c
    notify.c
    notify.h
    output_latency.c
    output_latency.h
    pdm_generator.c
    pdm_generator.h
    psybass.c
    psybass.h
    core_vreg.c
    core_vreg.h
    identify.c
    identify.h
    reset_info.c
    reset_info.h
    subharm.c
    subharm.h
    tube.c
    tube.h
    limiter.c
    limiter.h
    siggen.c
    siggen.h
    rta_bass.c
    rta_bass.h
    rta_bass_tables.h
    rta.c
    rta.h
    rta_fft.c
    rta_fft.h
    rta_tables.h
    soft_vcxo.c
    soft_vcxo.h
    spdif_input.c
    spdif_input.h
    uart_control.c
    uart_control.h
    upmix.c
    upmix.h
    usb_audio.c
    usb_audio.h
    vendor_commands.c
    vendor_commands.h
    usb_descriptors.c
    usb_descriptors.h
    usb_feedback_controller.c
    usb_feedback_controller.h
    tusb_config.h
)

if (PICO_PLATFORM STREQUAL "rp2040")
    target_sources(DSPi PRIVATE dsp_process_rp2040.S)
endif()

# DSPI_LOOPBACK (debug/verification only): fold a USB audio CAPTURE function
# into DSPi that streams output slot 0 back to the host (replaces the external
# USBrx recorder).  Configure dedicated build dirs with -DDSPI_LOOPBACK=ON;
# normal build dirs leave it OFF so release artifacts are unaffected.
option(DSPI_LOOPBACK "Build the USB audio loopback capture (output slot 0 -> host)" OFF)
if (DSPI_LOOPBACK)
    target_sources(DSPi PRIVATE loopback.c loopback.h)
    set_source_files_properties(loopback.c PROPERTIES COMPILE_FLAGS "-O3")
    target_compile_definitions(DSPi PRIVATE DSPI_LOOPBACK)
endif()

# Default core voltage at the 307.2 MHz clock (core_vreg.h).  A per-device
# selection stored in the flash directory overrides it; this is only the value
# a fresh or reset device starts from.  Some RP2350 parts hang at 1.15 V
# (upstream issue #83).
set(DSPI_VREG_MV 1150 CACHE STRING "Default core voltage in mV: 1150, 1200, 1250 or 1300")
set_property(CACHE DSPI_VREG_MV PROPERTY STRINGS 1150 1200 1250 1300)
target_compile_definitions(DSPi PRIVATE DSPI_VREG_MV=${DSPI_VREG_MV})

# Hardware revision string reported by EXT_IDENTIFY (identify.h), with the
# PICO_BOARD the build targets.  Empty by default; a board build sets it,
# e.g. -DDSPI_HW_REV="Board rev A".  At most 31 characters are reported.
set(DSPI_HW_REV "" CACHE STRING "Hardware revision string reported by EXT_IDENTIFY (max 31 chars)")
set_source_files_properties(identify.c PROPERTIES COMPILE_DEFINITIONS
    "DSPI_HW_REV=\"${DSPI_HW_REV}\";DSPI_BOARD_NAME=\"${PICO_BOARD}\"")

# DSPI_USB_MIDI: append a class-compliant USB MIDI function ("DSPi Control")
# that carries the vendor command surface as SysEx, for hosts without access
# to vendor control requests (CoreMIDI on iPhone).  Interfaces 0/1/2 and the
# MS OS 2.0 set are unchanged; bcdDevice is bumped.  OFF builds are
# byte-identical to a build without this code.  DSPI_USB_MIDI_MFR_ID sets the
# SysEx manufacturer ID (default 0x7D, the non-commercial/development ID; a
# registered ID is 1 byte or 3 bytes "0x00,0xNN,0xNN").
# See Documentation/Features/usb_midi_control_spec.md.
option(DSPI_USB_MIDI "Build the USB MIDI control channel (SysEx tunnel)" OFF)
set(DSPI_USB_MIDI_MFR_ID "0x7D" CACHE STRING "USB MIDI control SysEx manufacturer ID (1 or 3 comma-separated bytes)")
if (DSPI_USB_MIDI)
    target_sources(DSPi PRIVATE midi_control.c midi_control.h midi_frame.c midi_frame.h)
    target_compile_definitions(DSPi PRIVATE DSPI_USB_MIDI DSPI_USB_MIDI_MFR_ID=${DSPI_USB_MIDI_MFR_ID})
endif()

# DSPI_CLOCK_DIAG (bench instrumentation): clock/servo/ring diagnostics and
# the REQ_GET_CLOCK_DIAG (0x82) snapshot read by tools/clkdiag_poll.py.
# Release builds leave it OFF; 0x82 then answers with zero bytes.
option(DSPI_CLOCK_DIAG "Build the clock/audio-path diagnostics (vendor GET 0x82)" OFF)
if (DSPI_CLOCK_DIAG)
    target_compile_definitions(DSPi PRIVATE DSPI_CLOCK_DIAG=1)
endif()

# DSPI_LOOP_PROF (bench instrumentation): worst time per main-loop section,
# read through REQ_GET_STATUS 64+ (loop_prof.h). Release builds leave it OFF.
option(DSPI_LOOP_PROF "Build the main-loop section profiler (REQ_GET_STATUS 64+)" OFF)
if (DSPI_LOOP_PROF)
    target_sources(DSPi PRIVATE loop_prof.c loop_prof.h)
    target_compile_definitions(DSPi PRIVATE DSPI_LOOP_PROF=1)
endif()

if (PICO_PLATFORM STREQUAL "rp2040")
    # Two output slots: size the S/PDIF and I2S instance registries to match
    # (NUM_SPDIF_INSTANCES in config.h; the libraries default to 4).
    target_compile_definitions(DSPi PRIVATE PICO_AUDIO_SPDIF_MAX_INSTANCES=2 PICO_AUDIO_I2S_MAX_INSTANCES=2)
    # RP2040: SPDIF RX on PIO1 SM2 (SM0=PDM; SM1 free since MCK moved to
    # CLK_GPOUT). I2S RX reuses the same SM when SPDIF RX is inactive.
    target_compile_definitions(DSPi PRIVATE PICO_SPDIF_RX_PIO=1)
    # Hardware divider aeabi shims used by the fixed-point audio path; RP2350 uses native SDIV/UDIV.
    target_compile_definitions(DSPi PRIVATE PICO_DIVIDER_IN_RAM=1)
    # 64-bit mul and clz shims (feedback math, float internals); native on RP2350.
    target_compile_definitions(DSPi PRIVATE PICO_INT64_OPS_IN_RAM=1 PICO_BITS_IN_RAM=1)
else()
    # RP2350: SPDIF RX on PIO2 (dedicated block, proven working).
    # I2S RX reuses the same SM when SPDIF RX is inactive.
    target_compile_definitions(DSPi PRIVATE PICO_SPDIF_RX_PIO=2)
    # Float bass kernel: same FP-contraction rule as dsp_pipeline.c (8 VFMAs -> 0,
    # unmeasured). RP2040's fixed-point build keeps -O2; -O3 only added 1.6 KB of RAM code.
    set_source_files_properties(rta_bass.c PROPERTIES COMPILE_FLAGS "-O3 -ffp-contract=off")
endif()
# PICO_FLASH_SPI_CLKDIV=6 is set at the top-level CMakeLists so it reaches
# the boot2 build (target-level defines don't propagate to it).

# XIP execution: cold code runs from flash through the XIP cache; hot
# audio/USB code stays in RAM via .time_critical / __not_in_flash_func
# attributes and the RAM code pull list in the custom scripts below.
# scripts/check_ram_placement.py enforces the hot-symbol placement.
pico_set_binary_type(DSPi default)

if (PICO_PLATFORM STREQUAL "rp2040")
    pico_set_linker_script(DSPi ${CMAKE_CURRENT_SOURCE_DIR}/memmap_dspi_rp2040_xip.ld)
else()
    pico_set_linker_script(DSPi ${CMAKE_CURRENT_SOURCE_DIR}/memmap_dspi_rp2350_xip.ld)
endif()

pico_generate_pio_header(DSPi ${CMAKE_CURRENT_SOURCE_DIR}/i2s_input.pio)
pico_generate_pio_header(DSPi ${CMAKE_CURRENT_SOURCE_DIR}/adat_input.pio)

# DSPI_ALINK (WP LK5): the multi-unit audio link receiver, INPUT_SOURCE_ALINK.
# RP2350 only (PIO2, DMA 5/6, the M33 decoder).  The decoder (alink/) is the
# portable C of LK1/LK5 plus the generated M33 assembly; its hot functions go
# to .time_critical like DSP_TIME_CRITICAL.  DSPI_ALINK_DECODE_CORE1 moves the
# decode service to the Core 1 EQ worker (alink_input.h).
# Deprecated spellings, accepted for one release: -DDSPI_LINK and
# -DDSPI_LINK_DECODE_CORE1 (renamed for the alink naming rule, WP ALINK2).
foreach(_alink_opt DSPI_ALINK DSPI_ALINK_DECODE_CORE1)
    string(REPLACE "DSPI_ALINK" "DSPI_LINK" _alink_old ${_alink_opt})
    if (DEFINED ${_alink_old})
        message(WARNING "${_alink_old} is deprecated: use ${_alink_opt} (taking ${_alink_old}=${${_alink_old}})")
        set(${_alink_opt} ${${_alink_old}} CACHE BOOL "" FORCE)
        unset(${_alink_old} CACHE)
        unset(${_alink_old})
    endif()
endforeach()
option(DSPI_ALINK "Build the alink receiver input (RP2350)" ON)
option(DSPI_ALINK_DECODE_CORE1 "Run the alink decoder on Core 1 in EQ-worker mode" OFF)
if (DSPI_ALINK AND NOT PICO_PLATFORM STREQUAL "rp2040")
    target_sources(DSPi PRIVATE
        alink/alink_codec.c
        alink/alink_fast.c
        alink/alink_phase.c
        alink/bench_trim.c
        alink/alink_fast_m33.S
        alink/alink_fast_m33_loop.S
    )
    set_source_files_properties(alink_input.c alink/alink_fast.c PROPERTIES COMPILE_FLAGS "-O3")
    foreach(p alink_rx_20 alink_rx_10 alink_rx_5)
        pico_generate_pio_header(DSPi ${CMAKE_CURRENT_SOURCE_DIR}/${p}.pio)
    endforeach()
    target_compile_definitions(DSPi PRIVATE DSPI_ALINK=1 ALINK_FAST_M33=1 ALINK_FAST_CRC_DMA=1
        "ALINK_FAST_HOT=__attribute__((section(\".time_critical.alink\")))")
    if (DSPI_ALINK_DECODE_CORE1)
        target_compile_definitions(DSPi PRIVATE DSPI_ALINK_DECODE_CORE1=1)
    endif()
endif()

# -- WP FWSP1 -- DSPI_ALINK_SPDIF: the alink time base carried on S/PDIF
# (alink_protocol_spec.md 12).  RP2350 only (PLAN-AT OD-ATm: RP2040 is
# "Later", its .data unchanged).  The S/PDIF carriage codec (portable C, its
# block builder RAM-resident for the transmit filler), the transmit library's
# user-bit table (PICO_AUDIO_SPDIF_UBITS) and the receiver's user-bit
# collector (PICO_SPDIF_RX_UBITS).  The roles are WP FWSP2.
option(DSPI_ALINK_SPDIF "Build the alink time base on S/PDIF (user-bit superframes, RP2350)" ON)
if (DSPI_ALINK_SPDIF AND NOT PICO_PLATFORM STREQUAL "rp2040")
    target_sources(DSPi PRIVATE alink/alink_spdif_codec.c)
    # -- WP FWSP2 -- ALINK_SPDIF_HOT is left empty (the codec in flash): the
    # roles stage every block's superframe from the main loop and the RAM
    # filler only copies it (alink_spdif_port.c), so nothing in RAM calls the
    # codec, and its 400 bytes stay out of .data.
    target_compile_definitions(DSPi PRIVATE DSPI_ALINK_SPDIF=1
        PICO_AUDIO_SPDIF_UBITS=1 PICO_SPDIF_RX_UBITS=1)
endif()
# -- end WP FWSP1 --

# DSPI_ALINK_USB (WP USB1): alink USB-direct units.  SOF-locked clock, USB-frame
# time base, phase lock and apply-at-frame over USB (EXT_ALINK_USB, spec 2.9).
# RP2040 and RP2350.  Opt-in at run time (mode 0 by default: stock behaviour).
# It reuses alink/alink_phase.c (built above on alink builds).
# DSPI_ALINK_USB_GPIO=<pin>: bench builds only, a GPIO pulsed at every 128th
# SOF and at SYNC_PULSE ops (Documentation/Bench/usb_direct_bench.md E0).
option(DSPI_ALINK_USB "Build the alink USB-direct sync (SOF lock, phase lock)" ON)
set(DSPI_ALINK_USB_GPIO "" CACHE STRING "Bench only: GPIO for the SOF / SYNC_PULSE marker (empty = none)")
if (DSPI_ALINK_USB)
    target_sources(DSPi PRIVATE alink_usb.c alink_usb/alink_usb_core.c)
    if (NOT (DSPI_ALINK AND NOT PICO_PLATFORM STREQUAL "rp2040"))
        target_sources(DSPi PRIVATE alink/alink_phase.c)
    endif()
    target_compile_definitions(DSPi PRIVATE DSPI_ALINK_USB=1)
    if (PICO_PLATFORM MATCHES "rp2350")
        target_compile_definitions(DSPi PRIVATE ALINK_USB_HW_TIMESTAMP=1)
    endif()
    if (NOT DSPI_ALINK_USB_GPIO STREQUAL "")
        target_compile_definitions(DSPi PRIVATE DSPI_ALINK_USB_GPIO=${DSPI_ALINK_USB_GPIO})
    endif()
endif()

# -- WP FWTB1 -- the time-base contract's control plane (EXT_TIME_BASE,
# EXT_SIGGEN_TIMELINE, event 0xE4) and apply ops 9 SIGGEN_START / 10
# SIGGEN_STOP: RP2350 builds with a time base (the alink or USB-direct).  Never
# RP2040 (PLAN-AT OD-ATm: its RAM is spent); DSPI_SIGGEN_SYNC is 0 there.
if (NOT PICO_PLATFORM STREQUAL "rp2040" AND (DSPI_ALINK OR DSPI_ALINK_USB OR DSPI_ALINK_SPDIF))
    target_sources(DSPi PRIVATE timebase.c timebase_port.c)
    target_compile_definitions(DSPi PRIVATE DSPI_SIGGEN_SYNC=1)
else()
    target_compile_definitions(DSPi PRIVATE DSPI_SIGGEN_SYNC=0)
endif()
# -- end WP FWTB1 --

# -- WP FWSP2 -- the S/PDIF time-base roles (EXT_ALINK_SPDIF 0x8020-0x8022,
# time base 3; alink_protocol_spec.md 12, extension_channel_spec.md 2.10):
# the source's counter, epochs and broadcast, the follower's phase lock.
# RP2350 with DSPI_ALINK_SPDIF (the K340 default); never RP2040.  The roles
# reuse alink/alink_phase.c (built above on alink or USB-direct builds).
if (DSPI_ALINK_SPDIF AND NOT PICO_PLATFORM STREQUAL "rp2040")
    target_sources(DSPi PRIVATE alink_spdif.c alink_spdif_port.c)
    # review fwbc N7: the source's first epoch byte is random (get_rand_32()).
    target_link_libraries(DSPi pico_rand)
    if (NOT DSPI_ALINK AND NOT DSPI_ALINK_USB)
        target_sources(DSPi PRIVATE alink/alink_phase.c)
    endif()
endif()
# -- end WP FWSP2 --

# -- WP SCOPE1 -- scope marker, TEST BUILDS ONLY (off by default).
# -DALINK_SCOPE_MARKER=ON: the marker on GPIO 22 (Pico pin 29), the bench pin;
# -DALINK_SCOPE_MARKER_GPIO=<pin> picks another (fallback GPIO 21, Pico pin 27)
# and also turns it on.  The pin rises when output sample index M (a multiple of
# ALINK_SCOPE_MARKER_N, a power of two, default 4096 = 11.7 Hz at 48 kHz) on the
# shared time base (USB S in EXT_ALINK_USB mode 2, or the alink frame F) is
# fetched for the I2S/S/PDIF output.  Optional ALINK_SCOPE_MARKER_LOCK_GPIO=<pin>:
# high while phase-locked (no default).  Documentation/Bench/scope_marker.md.
option(ALINK_SCOPE_MARKER "Test only: GPIO marker on the shared time base (GPIO 22 unless ALINK_SCOPE_MARKER_GPIO)" OFF)
set(ALINK_SCOPE_MARKER_GPIO "" CACHE STRING "Test only: GPIO of the time-base marker (empty: 22 with ALINK_SCOPE_MARKER=ON, else none)")
set(ALINK_SCOPE_MARKER_LOCK_GPIO "" CACHE STRING "Test only: GPIO high while phase-locked (empty = none)")
set(ALINK_SCOPE_MARKER_N "4096" CACHE STRING "Test only: marker period in samples (power of two, 256..32768)")
set(_scope_pin "${ALINK_SCOPE_MARKER_GPIO}")
if (ALINK_SCOPE_MARKER AND _scope_pin STREQUAL "")
    set(_scope_pin 22)
endif()
if (NOT _scope_pin STREQUAL "")
    if (DSPI_ALINK_DECODE_CORE1)
        message(FATAL_ERROR "the scope marker needs the alink decode on Core 0 (DSPI_ALINK_DECODE_CORE1=OFF)")
    endif()
    if (DSPI_ALINK_USB AND "${DSPI_ALINK_USB_GPIO}" STREQUAL "${_scope_pin}")
        message(FATAL_ERROR "scope marker GPIO ${_scope_pin} is also DSPI_ALINK_USB_GPIO: pick one")
    endif()
    if ("${ALINK_SCOPE_MARKER_LOCK_GPIO}" STREQUAL "${_scope_pin}")
        message(FATAL_ERROR "scope marker and lock pin are both GPIO ${_scope_pin}")
    endif()
    target_sources(DSPi PRIVATE scope_marker.c)
    target_compile_definitions(DSPi PRIVATE ALINK_SCOPE_MARKER_GPIO=${_scope_pin}
        ALINK_SCOPE_MARKER_N=${ALINK_SCOPE_MARKER_N}u)
    if (NOT ALINK_SCOPE_MARKER_LOCK_GPIO STREQUAL "")
        target_compile_definitions(DSPi PRIVATE ALINK_SCOPE_MARKER_LOCK_GPIO=${ALINK_SCOPE_MARKER_LOCK_GPIO})
    endif()
    message(STATUS "WP SCOPE1 scope marker: GPIO ${_scope_pin}, lock GPIO '${ALINK_SCOPE_MARKER_LOCK_GPIO}', N ${ALINK_SCOPE_MARKER_N} (test build)")
endif()

target_include_directories(DSPi PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_BINARY_DIR}/generated
)

# RELEASE (default OFF): a build meant to be published.  Every build then
# refuses (and deletes the previous DSPi.* outputs) unless HEAD is exactly a
# tag, the tree is clean and the tag matches FW_VERSION_* in config.h; a
# passing build also copies the UF2 to release/DSPi-<tag>-<variant>.uf2 with a
# .sha256.  Dev builds (OFF) are unaffected.  See Documentation/RELEASING.md.
option(RELEASE "Release build: require a clean, exactly tagged checkout" OFF)
if (RELEASE)
    foreach(_bench DSPI_LOOPBACK DSPI_CLOCK_DIAG DSPI_LOOP_PROF DSPI_DEBUG_PRINTF)
        if (${_bench})
            message(FATAL_ERROR "RELEASE build refused: ${_bench} is a bench option and must be OFF")
        endif()
    endforeach()
    if (ALINK_SCOPE_MARKER OR NOT ALINK_SCOPE_MARKER_GPIO STREQUAL "")   # -- WP SCOPE1 --
        message(FATAL_ERROR "RELEASE build refused: the scope marker (ALINK_SCOPE_MARKER*) is a test option")
    endif()
    # Variant suffix of the published file name: platform, MIDI, non-default
    # core voltage (K340: rp2350-midi-vreg1200).  Override with
    # -DRELEASE_VARIANT=<name>.
    set(_variant ${PICO_PLATFORM})
    string(REGEX REPLACE "-.*" "" _variant "${_variant}")   # rp2350-arm-s -> rp2350
    if (DSPI_USB_MIDI)
        string(APPEND _variant "-midi")
    endif()
    if (NOT DSPI_VREG_MV STREQUAL "1150")
        string(APPEND _variant "-vreg${DSPI_VREG_MV}")
    endif()
    set(RELEASE_VARIANT "${_variant}" CACHE STRING "Release file-name variant (DSPi-<tag>-<variant>.uf2)")
    message(STATUS "RELEASE build ON: variant '${RELEASE_VARIANT}'; the tag is checked at build time")
endif()

# Git build stamp, regenerated on EVERY build so the header tracks the
# checkout rather than the last configure. The script writes only on change,
# so dependents recompile only when the hash, dirty state, or date moved.
# With RELEASE it also enforces the tag rules above.
set(BUILD_INFO_HEADER ${CMAKE_CURRENT_BINARY_DIR}/generated/build_info.h)
add_custom_target(dspi_build_info
    COMMAND ${CMAKE_COMMAND}
        -DREPO_DIR=${CMAKE_CURRENT_SOURCE_DIR}
        -DOUT_FILE=${BUILD_INFO_HEADER}
        -DRELEASE=${RELEASE}
        -DCONFIG_H=${CMAKE_CURRENT_SOURCE_DIR}/config.h
        -DARTIFACT_DIR=${CMAKE_CURRENT_BINARY_DIR}
        -P ${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/gen_build_info.cmake
    BYPRODUCTS ${BUILD_INFO_HEADER}
    COMMENT "Stamping git build info"
    VERBATIM)
add_dependencies(DSPi dspi_build_info)

target_compile_definitions(DSPi PRIVATE
    AUDIO_FREQ_MAX=48000

    # S/PDIF output configuration (pins defined in config.h).  The output
    # rings use no DMA IRQ.
    PICO_AUDIO_SPDIF_PIO=0

    # S/PDIF RX: the only DMA IRQ user (spdif_input_init sets its priority).
    PICO_SPDIF_RX_DMA_IRQ=1

    # RAM-places the TinyUSB rp2040-port IRQ path; both platforms use this USB port.
    PICO_RP2040_USB_FAST_IRQ=1
    # SDK float shims go to .time_critical; used per block by the feedback servo and leveller.
    PICO_FLOAT_IN_RAM=1
    # Double shims too: the leveller's powf reaches double helpers per block.
    PICO_DOUBLE_IN_RAM=1
    # RP2040 mem_ops ROM shims (memset/memcpy wraps) go to RAM; called from core 1
    # and per-block paths. No effect on RP2350 (compiler mem ops; see linker script).
    PICO_MEM_IN_RAM=1
    # RAMDIET 2026-11-24.  No allocator is linked (malloc/calloc/realloc/free/
    # _sbrk are absent from every image), so the crt0 .heap spacer is only a
    # 2 KB reservation; _sbrk would still grow into the gap below .slot_rings
    # (__StackLimit) if anything ever allocated.
    PICO_HEAP_SIZE=0
    # Alarm pool entries 16 -> 8 (24 B each).  The only users are the S/PDIF RX
    # block timeout (one live alarm, cancelled and re-armed per block from the
    # DMA ISR; a cancelled entry is reclaimed in the timer IRQ) and
    # best_effort_wfe_or_timeout (one per core): peak about 5.  Below 8 the
    # S/PDIF RX timeout could be lost silently (alarm_pool_add_alarm_at = -1).
    PICO_TIME_DEFAULT_ALARM_POOL_MAX_TIMERS=8
    # Shared IRQ handler slots 4 -> 3 (12 B of RAM code each).  Exactly two are
    # installed: the USB controller (dcd_init) and the S/PDIF RX DMA IRQ; a
    # fourth install would hard_assert at init, loudly.
    PICO_MAX_SHARED_IRQ_HANDLERS=3
)

target_link_libraries(DSPi
    pico_stdlib
    pico_multicore
    pico_unique_id
    hardware_pwm
    hardware_flash
    hardware_adc
    hardware_i2c
    pico_i2c_slave
    pico_audio_spdif_multi
    pico_audio_i2s_multi
    pico_spdif_rx
    tinyusb_device
)

# Debug UART removed; GPIO 16/17 are freed for the UART control interface.
pico_enable_stdio_uart(DSPi 0)

pico_add_extra_outputs(DSPi)

if (RELEASE)
    # Publishable copy named from the stamp actually compiled in.  A POST_BUILD
    # step would not run when the elf is already up to date (e.g. a second
    # build of the same tag), so this is an always-run target after DSPi.
    add_custom_target(dspi_release_artifact ALL
        COMMAND ${CMAKE_COMMAND}
            -DBUILD_INFO=${BUILD_INFO_HEADER}
            -DUF2=${CMAKE_CURRENT_BINARY_DIR}/DSPi.uf2
            -DOUT_DIR=${CMAKE_BINARY_DIR}/release
            -DVARIANT=${RELEASE_VARIANT}
            -P ${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/release_artifact.cmake
        VERBATIM)
    add_dependencies(dspi_release_artifact DSPi)
endif()

# DSPI_DEBUG_PRINTF: printf()/puts() diagnostics.  No stdio driver is linked
# (UART stdio is off above, no USB CDC), so their output goes nowhere; the
# default build compiles them out with dspi_no_printf.h (arguments still
# evaluated, formats still checked).  With them gone, the SDK panic() is the
# last stdio user: PICO_PANIC_FUNCTION= (empty) makes it halt directly on a
# breakpoint loop, as the stock panic does after printing to no driver
# (_exit -> __breakpoint loop).  No remaining snprintf() format uses a float
# conversion (display text and channel names use %s %d %u %c only), so the
# pico_printf float/exponential code is dropped too.  Turn ON only together
# with a stdio driver.
option(DSPI_DEBUG_PRINTF "Keep printf/puts diagnostics (only useful with a stdio driver)" OFF)
if (NOT DSPI_DEBUG_PRINTF)
    get_target_property(_dspi_c_sources DSPi SOURCES)
    list(FILTER _dspi_c_sources INCLUDE REGEX "\\.c$")
    file(GLOB _dspi_extras_c_sources
        ${CMAKE_CURRENT_SOURCE_DIR}/../pico-extras/src/rp2_common/pico_audio_i2s_multi/*.c
        ${CMAKE_CURRENT_SOURCE_DIR}/../pico-extras/src/rp2_common/pico_audio_spdif_multi/*.c
        ${CMAKE_CURRENT_SOURCE_DIR}/../pico-extras/src/rp2_common/pico_spdif_rx/*.c)
    set_property(SOURCE ${_dspi_c_sources} ${_dspi_extras_c_sources} APPEND PROPERTY
        COMPILE_OPTIONS -include ${CMAKE_CURRENT_SOURCE_DIR}/dspi_no_printf.h)
    target_compile_definitions(DSPi PRIVATE
        PICO_PANIC_FUNCTION=
        PICO_PRINTF_SUPPORT_FLOAT=0
        PICO_PRINTF_SUPPORT_EXPONENTIAL=0)
endif()
