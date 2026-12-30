# ax88179.device

SANA-II driver for ASIX AX88179 / AX88178A USB gigabit Ethernet adapters
(0B95:1790, 0B95:178A) on AmigaOS 4.1, written for the Mac mini G4 port.

The original AX88179 (bcdDevice 0100) has a single vendor-specific USB
configuration and no CDC-ECM mode, so it needs this driver; cdcecm.device
cannot drive it.

**Status:** version 0.5 works on a real Mac mini G4 under AmigaOS 4.1:
ping, full 1500-byte frames and fragmented 3000/8000-byte pings. It has
been tested with one adapter on two machines, so treat it as experimental.
Version 0.6 copies packets through the native hook that Roadshow offers
(`S2_SANA2HOOK`) instead of its 68k functions; tested on a 17" PowerBook G4
(PowerBook5,7): files identical both ways, 661 full packets a second (1 MB/s,
the limit of USB 1.1) at 4 % of the processor, fragmented pings of 8000 bytes.

## Building

```
make CC=$HOME/opt/ppc-amigaos/bin/ppc-amigaos-gcc
```

## Environment variables

Optional, read when the unit starts.

| Variable | Meaning |
|---|---|
| `AX_DEBUG=1` | write a log (`RAM:ax88179.log` unless `AX_LOG`) |
| `AX_LOG=<file>` | log file |
| `AX_MAC=xx:xx:xx:xx:xx:xx` | station address to use |

## Setting up the interface

Copy the driver to `DEVS:Networks/`, then add it with an interface file, e.g. `RAM:AX`:

```
device=DEVS:Networks/ax88179.device
unit=0
address=10.99.0.1
netmask=255.255.255.0
```

```
AddNetInterface RAM:AX
```

## Known limitation: same subnet as the built-in Ethernet

Give the adapter **its own subnet**. Roadshow cannot add a second interface
on the subnet the built-in Ethernet (gmac.device) already uses: a full
netmask fails with "Object exists". Working around that with a /32 netmask
brings the interface up and normal traffic works, but a fragmented IP
packet arriving on it (e.g. `ping -s 3000`) crashes Roadshow's
"TCP/IP Control" task.

This is not a driver fault. With the adapter on its own subnet, 3000- and
8000-byte fragmented pings pass with no loss on both ax88179.device and
cdcecm.device. Using the adapter as the only interface should also avoid it.

## Speed

The Mac mini G4 runs its USB ports through OHCI only (USB 1.1, 12 Mbit/s),
so throughput is about 1 MB/s whatever link speed the adapter reports.

## License

GPL-2.0-or-later; see `LICENSE`. The chip protocol follows Linux's
drivers (credited in the source); no code from AmigaOS itself is included.
The AmigaOS 4 SDK headers are needed to build it and are not part of this
repository.
