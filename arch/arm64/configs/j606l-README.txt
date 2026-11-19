Kernel configuration of the Lenovo Tab P11 (TB-J606L, SM6115)
==============================================================

One source tree and one set of built-in drivers for every system of the
tablet (LineageOS, Debian, postmarketOS/Nura):

  Android   make j606l_defconfig
            Everything built in, no modules: Android loads none, and the
            LineageOS build (TARGET_KERNEL_CONFIG := j606l_defconfig) would
            otherwise compile, sign and pack them into the vendor image.

  Linux     make j606l_defconfig j606l-modules.config
            The same kernel plus the modules of the distributions (generic
            USB devices, file systems, network and container features),
            installed from the linux-image package.

j606l_defconfig is a savedefconfig file: edit it with menuconfig and
"make savedefconfig", or by hand for single options. An option meant for
Linux only goes to j606l-modules.config as =m; a driver the tablet needs
on Android must be =y in j606l_defconfig.

Both files were generated on 2026-11-19 from the former fragments
(defconfig + j606l, -android, -lxc, -features, -trim and -pmos .config):
j606l_defconfig is that configuration after "make mod2noconfig", and
j606l-modules.config is what the Linux configuration has on top of it.
Their history is in git; what follows are the reasons behind the main
choices.

Boot and debugging
------------------
- Console on the screen and ramoops built in, for the early boot.
- PANIC_TIMEOUT=10: a hang or an oops reboots after 10 s instead of
  freezing the tablet until the power key is held; the warm reset keeps
  the log in ramoops, which a cold start through the charger mode would
  overwrite.
- QCOM_WDT: the APSS watchdog, kept alive by userspace (/dev/watchdog).
- USB configfs gadget built in, for a shell over USB from the initramfs.
- All the SM6115 drivers (UFS, SoundWire, WCD9370, LPASS macros, ...) are
  built in: nothing needs a module before the root file system is mounted.

Android
-------
- AOSP kernel/configs android-base.config (android-16), unchanged.
- F2FS_FS_SECURITY: SELinux labels on f2fs /data; UNICODE for casefold on
  /data (external_storage.casefold.enabled=1).
- FUSE_PASSTHROUGH_ANDROID: FUSE passthrough without CAP_SYS_ADMIN, used by
  MediaProvider (persist.sys.fuse.passthrough.enable) so that the reads and
  writes of /storage/emulated do not go through its daemon.
- NETFILTER_ADVANCED and the legacy tables: netd uses iptables-legacy.
- LSM list with SELinux; Debian selects AppArmor instead with lsm= on the
  command line.
- CPUSETS_V1: cpuset as cgroup v1 (cgroups.json of Android).
- MEMFD_ASHMEM_SHIM: ashmem on memfds (mainline has no /dev/ashmem).
- FTRACE and the tracepoints of the Android BPF programs (gpuMem,
  timeInState, memevents): without them system_server aborts reading the
  GPU memory.
- DEBUG_INFO_BTF (/sys/kernel/btf/vmlinux): the CO-RE BPF programs of
  Android (timeInState, dmabufIter) adapt to the kernel structures with it.
  The build needs pahole >= 1.22 (PAHOLE=): without it the option silently
  turns off.
- ARM64_LSE_EMULATION: ARMv8.1 LSE atomics emulated for binaries built for
  newer cores.
- NULL_TTY built in: Android boots with console=ttynull. fbcon takes the
  screen only at the first console output, so Android keeps the
  bootloader splash.

Containers
----------
LXC, Docker and podman: namespaces, cgroup v2, overlayfs, veth and bridge
with NAT, seccomp. xtables and iptables are built in, otherwise the rules
of Docker (iptables-nft and legacy) do not load. FHANDLE (containers with
systemd), CHECKSUM (DHCP on the bridge) and the *_DIAG options (CRIU), as
lxc-checkconfig asks. No KVM: the kernel starts at EL1.

Features for userspace
----------------------
- userfaultfd (ART's concurrent compacting GC, CRIU), multi-gen LRU, zram.
- PSI (lmkd, systemd-oomd, container statistics).
- exFAT and NTFS3 for drives formatted elsewhere (NTFS_FS stays off, it
  would make NTFS3 a module only).
- WireGuard; USB gadget functions for the tablet as a webcam (UVC) or a
  keyboard/mouse for the host; game controllers (Switch, PlayStation, Xbox).
- Generic USB devices on the OTG port (video, audio, network, serial,
  storage) built in, so that they work on Android too.
- bpftrace, bcc and perf probe support.
- TEO cpuidle governor next to menu, selectable at run time in
  /sys/devices/system/cpu/cpuidle/current_governor.

postmarketOS/Nura
-----------------
The requirements of "pmbootstrap kconfig check" (categories community and
uefi, checked on 2026-11-04): accessibility, containers, filesystems,
hardening, immutable images, iwd, netboot, netmount, nftables, UEFI
(EFI_ZBOOT), USB, waydroid, wine, wireguard and zram. Options that Android
needs stay built in where postmarketOS prefers modules. Not done yet: CFI
and Shadow Call Stack.

SECURITY_LOCKDOWN_LSM, required there, selects MODULE_SIG: the modules of
the Linux build are signed, which needs a host OpenSSL with CMS (not the
BoringSSL of the Android prebuilts).

Left out
--------
No drivers for hardware the SM6115 cannot have: other SoC families and
their clock, pin control and interconnect drivers, PCI Express (and with
it NVMe), SATA/PATA, wired Ethernet controllers, raw flash, hypervisor
guests, ACPI (the tablet boots with a device tree), panels other than the
Himax HX83102, and display blocks other than the DPU and the 14 nm DSI PHY
of SM6115. The generic USB class drivers stay.
