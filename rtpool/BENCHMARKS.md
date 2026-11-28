# USB4 small-packet latency and bulk throughput

These measurements come from two AMD Strix Halo hosts running development versions of the USB4 transport in October and November 2026. The tables were recalculated from archived per-host samples, sender counters and a Gufo decode trace. The public build has been checked separately. [Public build and test scope](README.md)

## Small-packet round-trip latency

On October 28, the hosts took turns sending a 64-byte request and receiving a 64-byte reply with busy CPU polling and no bulk traffic. The two-cable case sent a separate request on each cable and waited for both replies. All times are warm round trips in microseconds, measured on the initiating host.

| Cable | CPU transport median | CPU transport p99 | GPU producer/consumer median | GPU producer/consumer p99 |
|---|---:|---:|---:|---:|
| Cable 0 | 11.301 | 11.932 | 40.435 | 92.171 |
| Cable 1 | 12.684 | 13.806 | 42.629 | 92.672 |
| Both, 64 bytes per cable | 14.106 | 15.940 | 66.102 | 153.474 |

The CPU timer covered submission of prepared data, the peer's reply, and observation of both the returned data and local transmit completion. The GPU timer also covered producing and consuming the payloads on both hosts. Each row pools equal numbers from each initiator, with 4,000 measured CPU round trips and 1,024 GPU round trips. The nearest-rank percentiles exclude setup and warmup.

## Striped bulk throughput

On November 1, each host sent two concurrent flows of 1 MiB messages. The channel striped each message over four ring pairs across two USB4 cables. Each sender completed 32 GiB per trial. The timed window covered the final 31 GiB. All four paths carried bulk data and the receiver counts matched the sender counts.

| Trial | A → B (Gbit/s) | B → A (Gbit/s) | Full-duplex sum (Gbit/s) |
|---|---:|---:|---:|
| 1 | 51.73 | 51.52 | 103.25 |
| 2 | 51.16 | 50.41 | 101.56 |
| 3 | 50.40 | 48.84 | 99.24 |
| **Mean** | **51.09** | **50.26** | **101.35** |

Each directional rate counts completed sender payload bytes over that sender's elapsed time. The full-duplex column adds the two unrounded rates. These trials carried bulk traffic only.

### Bulk alongside latency-sensitive requests

In separate 60-second runs on November 1, each host ran 24 background CPU workers. The channel allowed 128 KiB of bulk data per ring in 64 KiB chunks. The latency timer started when the urgent request became ready and stopped when the sender observed the 64-byte acknowledgement. The peer acknowledged only after assembling the entire request.

| Urgent request | Full-duplex bulk payload (Gbit/s) | ACK p99 on A (µs) | ACK p99 on B (µs) |
|---|---:|---:|---:|
| 4 KiB | 86.67 | 182.660 | 183.031 |
| 64 KiB | 84.29 | 213.177 | 213.537 |

Every offered request received an acknowledgement in each run, with 79,931 requests from A and 80,054 from B. The bulk rates exclude urgent payloads and acknowledgements.

## Small exchanges during Qwen decode

A November 3 Gufo two-rank decode trace captured one 48-token run. Each rank's calibrated GPU clock measured the interval from its local producer becoming ready to observing the peer result. This timing includes waiting for the peer to produce its data.

| Exchange | Samples per rank | A median (µs) | A p99 (µs) | B median (µs) | B p99 (µs) |
|---|---:|---:|---:|---:|---:|
| 8-byte candidate exchange | 47 | 43.28 | 106.04 | 70.97 | 104.31 |
| 10 KiB activation exchange | 4,512 | 18.79 | 31.26 | 19.60 | 31.90 |

With 47 candidate exchanges per rank, the nearest-rank p99 is the largest observation on that rank.
