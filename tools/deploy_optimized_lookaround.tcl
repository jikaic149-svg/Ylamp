# One explicitly authorized image replacement. Ordinary connection only.
# All paths/sizes/addresses are supplied by the ELF/hash-checked Python owner.
source [find interface/stlink.cfg]
source [find target/stm32h7x.cfg]
gdb port disabled
tcl port disabled
telnet port disabled
adapter speed 1000
reset_config none
stm32h7x.cpu0 configure -event examine-end {} -work-area-backup 1
init
targets stm32h7x.cpu0
poll
if {[stm32h7x.cpu0 curstate] ne "running"} {error TARGET_NOT_RUNNING}
set uid [read_memory 0x1ff1e800 32 3]
set id [lindex [read_memory 0x5c001000 32 1] 0]
if {$id != 0x10016483 || [lindex $uid 0] != 0x420030 ||
    [lindex $uid 1] != 0x31345106 || [lindex $uid 2] != 0x38373332} {error WRONG_BOARD}
echo "UID_OK [format %08X-%08X-%08X [lindex $uid 0] [lindex $uid 1] [lindex $uid 2]]"
set folder $::env(VC_FOLDER)
set action $::env(VC_ACTION)
set image $::env(VC_IMAGE)
set old $::env(VC_OLD)
set size $::env(VC_SIZE)
set oldsize $::env(VC_OLDSIZE)
if {$action eq "before"} {
    dump_image $folder/before_running.bin 0x08000000 $oldsize
    dump_image $folder/before_control.bin $::env(VC_OLD_STATUS) $::env(VC_STATUS_SIZE)
    if {[info exists ::env(VC_OLD_RESET_FLAGS)]} {
        dump_image $folder/before_reset_flags.bin $::env(VC_OLD_RESET_FLAGS) 4
        dump_image $folder/before_tick.bin $::env(VC_OLD_TICK) 4
    }
    echo BEFORE_READ_COMPLETE
} elseif {$action eq "wait"} {
    # Read-only local-KEY state: the public USB status intentionally hides it.
    # Exact old-ELF ABI and sizes are frozen/verified by the Python owner.
    dump_image $folder/wait_owner.bin $::env(VC_OLD_OWNER) $::env(VC_OLD_OWNER_BYTES)
    dump_image $folder/wait_trajectory.bin $::env(VC_OLD_TRAJECTORY) $::env(VC_OLD_TRAJECTORY_BYTES)
    echo WAIT_READ_COMPLETE
} elseif {$action eq "write"} {
    if {[file exists $folder/before_flash_1MiB.bin] ||
        [file exists $folder/writeback.bin] ||
        [file size $image] != $size || [file size $old] != $oldsize} {error BAD_OR_USED_PATH}
    halt
    # Before the first erase, failure leaves the original image running.
    if {[catch {
        dump_image $folder/before_flash_1MiB.bin 0x08000000 0x100000
        if {[file size $folder/before_flash_1MiB.bin] != 0x100000} {error INCOMPLETE_BACKUP}
        verify_image $folder/before_flash_1MiB.bin 0x08000000 bin
        echo BACKUP_VERIFIED
        verify_image $old 0x08000000 bin
        echo OLD_IMAGE_VERIFIED
    } why]} {resume;error $why}
    flash probe 0
    flash write_image erase $image 0x08000000 bin
    verify_image $image 0x08000000 bin
    dump_image $folder/writeback.bin 0x08000000 $size
    if {[file size $folder/writeback.bin] != $size} {error INCOMPLETE_WRITEBACK}
    echo WRITE_VERIFIED
    cortex_m reset_config sysresetreq
    reset run
    poll
    if {[stm32h7x.cpu0 curstate] ne "running"} {error RESET_NOT_RUNNING}
    echo RESET_RUNNING
} elseif {$action eq "read" || $action eq "final"} {
    foreach moment {BEFORE AFTER} {
        set d [lindex [read_memory 0xe000edf0 32 1] 0]
        set f [read_memory 0xe000ed28 32 2]
        echo "$moment DHCSR [format 0x%08x $d] CFSR_HFSR $f"
        if {($d & 0x20000) || [lindex $f 0] || [lindex $f 1]} {error CORE_HALTED_OR_FAULTED}
        if {$moment eq "BEFORE"} {dump_image $folder/${action}_running.bin 0x08000000 $size}
    }
    dump_image $folder/${action}_control.bin $::env(VC_STATUS) $::env(VC_STATUS_SIZE)
    dump_image $folder/${action}_stack.bin $::env(VC_STACK) 4
    if {[info exists ::env(VC_RESET_FLAGS)]} {
        dump_image $folder/${action}_reset_flags.bin $::env(VC_RESET_FLAGS) 4
        dump_image $folder/${action}_tick.bin $::env(VC_TICK) 4
    }
    if {$action eq "final"} {
        dump_image $folder/preset_status.bin $::env(VC_PRESET) 32
        dump_image $folder/preset_points.bin $::env(VC_POINTS) $::env(VC_POINT_BYTES)
        dump_image $folder/preset_program.bin $::env(VC_PROGRAM) 44
    }
    echo RUNNING_READ_COMPLETE
} else {error UNKNOWN_ACTION}
shutdown
