# Source history and licenses

The immediate upstream is **ciru-ai/CiruStrixLink** at `1c7f1ae89298c5be2ac4f916b589c77a10c903d8`. Its first fifteen Linux patches carry the zero-copy and DMA-BUF work from **Jonathan Yates’s strix-rdma**, revision `06c1836e220dfc21becfc350e62d173861a8ac56`. Ciru added the sixteenth patch for stale MSI-X completion status. The original patches retain contributor names and sign-offs. [Ciru source revision](https://github.com/ciru-ai/CiruStrixLink/tree/1c7f1ae89298c5be2ac4f916b589c77a10c903d8) · [Original strix-rdma revision](https://github.com/jyatesdotdev/strix-rdma/tree/06c1836e220dfc21becfc350e62d173861a8ac56) · [Ciru’s patch provenance](../kernel/linux-7.2.2/README.md)

The custom sidecar descends from the Linux USB4STREAM driver by **Alan Borzeszkowski and Mika Westerberg**, copyright Intel Corporation. The Thunderbolt service and NHI headers retain the notices for **Andreas Noever**, **Intel Corporation**, **Michael Jamet** and **Mika Westerberg**. The public CPU core patch targets the Linux stable v7.2.9 source and carries the Ciru/strix-rdma ring changes, CPU batch submission, bounded completion collection and the adapted receive HopID fix. [Linux USB4STREAM source](https://github.com/gregkh/linux/blob/5fce161649b4d779d1b76d9fcd52dc77779774b8/drivers/thunderbolt/stream.c)

## Runtime source selection

The development `cpu-range` branch was at `c53bfc44581803e3e6d198e89ec498be461b6b44`. Its build recipe and runtime profile identified the runtime and expected module pair. The checked-in driver on that branch predates the deployed receive-owner polling variant.

The sidecar source came from the archived build whose module source version was `AC9CA9BE9BDA914724AD9DA`; the matching development Thunderbolt core reported `87CF12C0875FD28C4D0D934`. Read-only checks returned these same values on both runtime nodes. A clean rebuild reproduced the sidecar source version. Its main C file is Git blob `9f418e78f4c3c67468a0428cf7c62f7b02dbbd84`. The userspace headers were compared with the development runtime’s vendored interface. [Exact sidecar import](https://github.com/Mythau/usb4-rtpool/tree/a1ae0b406db420fe8f3f92f6cee4c24e75e923a2/rtpool)

The default branch makes two historical GPU benchmark ioctls optional so normal CPU submission builds against the published CPU core. The development build also contained experimental GPU support in Thunderbolt and AMDGPU. The CPU patch here covers the core interfaces needed by the default module. [Build and verification scope](README.md)

## License scope

The upstream CiruStrixLink application carries the Apache License 2.0. Linux-derived kernel code and the kernel patch series are GPL version 2. The exported headers marked `GPL-2.0 WITH Linux-syscall-note` retain that exception. The imported standalone C++ headers and channel test carried no separate license notice in the source snapshot. [Ciru application license](../LICENSE) · [Linux copying terms](../kernel/linux-7.2.2/COPYING) · [GPL version 2](../kernel/linux-7.2.2/LICENSES/preferred/GPL-2.0) · [Linux syscall exception](../kernel/linux-7.2.2/LICENSES/exceptions/Linux-syscall-note)
