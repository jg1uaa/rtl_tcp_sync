# rtl_tcp_sync

---
## Description

A modified version of rtl-tcp using rtlsdr_read_sync()

The original rtl-tcp uses rtlsdr_read_*async*(). Due to limitationss in OpenBSD's libusb implementation, the original version does work correctly on that platform. Therefore, this version has been rewritten with rtlsdr_read_*sync*().

## Differences from the original rtl-tcp

Options:

<dl>
 <dt><code>-b</code>
 <dd>Specifies the receive buffer size in kilobytes (kB) from the RTL2832 device, rather than the number of buffers.
 <dt><code>-n</code>
 <dd>Removed (not available)
 <dt><code>-D [value]</code>
 <dd>Direct sampling mode: 0 = disabled, 1 = enabled (input 1/I), 2 = enabled (input 2/Q)
</dl>

*Note: Log and error messages are not compatible with the original version.*

## License

GPL-2.0
