# Building the USB4 transport

`thunderbolt_rtpool` exposes one character device per ring pair. The C++17 interface binds each pair to its peer, registers DMA-BUF windows and coordinates messages across two cables. An application supplies the DMA-BUF exporter and exchanges link information over a separate control connection. [Channel protocol and buffer lifetime](docs/channel.txt)

## Userspace

On Linux, run these commands from the root of this fork with GNU Make, a C++17 compiler and Linux userspace headers installed.

```sh
make -C rtpool check
```

This builds a link information example and runs the mock-channel test. To query protocol and frame geometry on a system that already has the driver loaded, set `RTPOOL_DEVICE` to an **unused** endpoint. Opening an endpoint claims it exclusively until the example exits.

```sh
rtpool/build/link-info "${RTPOOL_DEVICE:?set this to an unused rtpool device}"
```

Applications include `userspace/range_queue.hpp` and `userspace/unified_channel.hpp`, with both `rtpool/include` and `rtpool/userspace` on the compiler include path. Frame geometry, peer identity and range ownership are validated by the link and queue interfaces.

## Kernel build

The CPU data path needs the batch enqueue and direct completion interfaces in the supplied core patch. The patch also carries the ThunderboltIP receive HopID ownership fix for systems sharing the link with networking. Use a fresh Linux **v7.2.9** tree. Kernel configuration, drivers and symbol versions must match across the kernel and external module. [Linux stable base](https://github.com/gregkh/linux/tree/5fce161649b4d779d1b76d9fcd52dc77779774b8)

The following is the small x86-64 **compile-check configuration**. For a hardware build, supply the kernel configuration for that machine, including its normal platform, graphics, DMA-BUF and IOMMU support. The commands below only build files in a scratch directory.

```sh
# Run from the root of this fork.
transport="$PWD/rtpool"
scratch=$(mktemp -d)
git clone --depth 1 --branch v7.2.9 https://github.com/gregkh/linux.git "$scratch/linux"
kernel="$scratch/linux"
test "$(git -C "$kernel" rev-parse HEAD)" = 5fce161649b4d779d1b76d9fcd52dc77779774b8 || exit 1
git -C "$kernel" apply --check "$transport/kernel/linux-7.2.9-cpu.patch" &&
    git -C "$kernel" apply "$transport/kernel/linux-7.2.9-cpu.patch" || exit 1

(
    set -e
    cd "$kernel"
    make ARCH=x86_64 tinyconfig
    scripts/config -e 64BIT -e MODULES -e PCI -e PCI_MSI -e SYNC_FILE \
        -e NET -e NETDEVICES -e INET -m USB4 -m USB4_NET -e HIGH_RES_TIMERS -e SYSFS
    make ARCH=x86_64 olddefconfig
    make ARCH=x86_64 -j4
) || exit 1
cp -R "$transport" "$scratch/rtpool"
make -C "$scratch/rtpool" module KDIR="$kernel" ARCH=x86_64 W=1 KCFLAGS=-Werror
modinfo -F depends "$scratch/rtpool/driver/thunderbolt_rtpool.ko"
```

The resulting CPU module depends on `thunderbolt`. DMA-BUF registration is gated by `allow_import` and `CAP_SYS_RAWIO`. Both peers must agree on the transport and ring geometry. [ioctl definitions](include/rtpool-uapi.h)

## What was checked

| Check | Result |
| --- | --- |
| Development source identity | The archived sidecar rebuilt in an empty directory with the matching kernel build and symbol versions. Its `modinfo` source version matched the loaded sidecar on both runtime nodes. |
| Public CPU build | The patch applied to the three pinned Linux 7.2.9 source files. A fresh x86-64 build produced the kernel, `thunderbolt.ko`, `thunderbolt_net.ko` and the external `thunderbolt_rtpool.ko`. The external module passed `W=1 KCFLAGS=-Werror`. |
| Userspace | The example compiled and its usage path ran. The production channel template compiled against `RangeQueue`. The mock suite passed byte coverage, ordering, source lifetime, per-ring credits, 3,000 one-way reuses, paired shutdown and fault quarantine checks. |
| Historical benchmark interfaces | The two optional benchmark ioctls compiled with `RTPOOL_GPU_TRIALS=1` against the matching development Thunderbolt and AMDGPU symbol tables. They return `EOPNOTSUPP` in the default CPU build. |

Verification stopped at compilation, mock execution and read-only inspection of the loaded module versions. The public build has no hardware transfer, inference or performance result. [Provenance of the imported driver and its prerequisites](NOTICE.md)
