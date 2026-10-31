/*
 * MediaTek MUSB in peripheral mode, polled: the USB command channel on emerald (MT6789), behind the same
 * interface as Qualcomm's EFI_USB_DEVICE_PROTOCOL (efi.h), so that the loader's fastboot-protocol server,
 * and `xl` on the host, work as they do on the POCO. Included by loader.c (one translation unit).
 *
 * The hardware, from emerald's device tree and its kernel (drivers/misc/mediatek/usb20, drivers/phy/
 * mediatek/phy-mtk-tphy.c):
 *   - usb@11200000 "mediatek,mt6789-usb20": a Mentor MUSB with MediaTek's additions, 16 endpoints, dynamic
 *     FIFOs; here: endpoint 0 and endpoint 1 IN and OUT, bulk, 512 bytes, PIO (no DMA, no QMU)
 *   - its PHY, a T-PHY v2 at 0x11f40000: the U2 port's "com" bank at +0x300 (SSUSB_SIFSLV_V2_U2PHY_COM)
 *   - clocks: infracfg_ao CG 2 bit 1 (ifrao_ssusb) -- LK leaves them running (usbprobe, 28 October)
 * UEFI does not map either block (in the loader a read of them was a synchronous exception, 28 October), so
 * both are added to UEFI's memory space map as uncached MMIO first (DXE services: AddMemorySpace,
 * SetMemorySpaceAttributes), which makes CpuDxe map them.
 *
 * The PHY is brought up as phy-mtk-tphy.c does it for a device (u2_phy_instance_init, _power_on, _set_mode
 * PHY_MODE_USB_DEVICE: IDDIG forced to 1, VBUSVALID and AVALID forced on); the core then soft-connects
 * at high speed. Endpoint 0 answers the standard requests itself (the descriptors are the caller's),
 * as drivers/misc/mediatek/usb20/musb_gadget_ep0.c drives the same registers.
 */

#define MUSB_PHYS               0x11200000ULL
#define TPHY_PHYS               0x11f40000ULL
#define U2COM                   (TPHY_PHYS + 0x300)

/* MUSB (mtk_musb_reg.h) */
#define M_FADDR                 0x00
#define M_POWER                 0x01
#define M_INTRTX                0x02
#define M_INTRRX                0x04
#define M_INTRTXE               0x06
#define M_INTRRXE               0x08
#define M_INTRUSB               0x0a
#define M_INTRUSBE              0x0b
#define M_INDEX                 0x0e
#define M_CSR0                  0x12            /* indexed: 0x10 + MUSB_TXCSR; endpoint 0's CSR0 */
#define M_TXMAXP                0x10
#define M_TXCSR                 0x12
#define M_RXMAXP                0x14
#define M_RXCSR                 0x16
#define M_RXCOUNT               0x18            /* COUNT0 for endpoint 0 */
#define M_FIFO(n)               (0x20 + 4 * (n))
#define M_DEVCTL                0x60
#define M_TXFIFOSZ              0x62
#define M_RXFIFOSZ              0x63
#define M_TXFIFOADD             0x64
#define M_RXFIFOADD             0x66
#define M_L1INTS                0xa0
#define M_L1INTM                0xa4

#define POWER_SOFTCONN          0x40
#define POWER_HSENAB            0x20
#define POWER_HSMODE            0x10
#define INTR_SUSPEND            0x01
#define INTR_RESUME             0x02
#define INTR_RESET              0x04
#define INTR_DISCONNECT         0x20

#define CSR0_RXPKTRDY           0x0001
#define CSR0_TXPKTRDY           0x0002
#define CSR0_SENTSTALL          0x0004
#define CSR0_DATAEND            0x0008
#define CSR0_SETUPEND           0x0010
#define CSR0_SENDSTALL          0x0020
#define CSR0_SVDRXPKTRDY        0x0040
#define CSR0_SVDSETUPEND        0x0080
#define CSR0_FLUSHFIFO          0x0100

#define TXCSR_TXPKTRDY          0x0001
#define TXCSR_FIFONOTEMPTY      0x0002
#define TXCSR_FLUSHFIFO         0x0008
#define TXCSR_SENTSTALL         0x0020
#define TXCSR_CLRDATATOG        0x0040
#define TXCSR_MODE              0x2000          /* the endpoint transmits */
#define RXCSR_RXPKTRDY          0x0001
#define RXCSR_FLUSHFIFO         0x0010
#define RXCSR_SENTSTALL         0x0040
#define RXCSR_CLRDATATOG        0x0080

/* T-PHY U2 "com" bank (phy-mtk-tphy.c) */
#define U3P_USBPHYACR0          0x000
#define U3P_USBPHYACR5          0x014
#define U3P_USBPHYACR6          0x018
#define U3P_U2PHYACR4           0x020
#define U3P_U2PHYDTM0           0x068
#define U3P_U2PHYDTM1           0x06c
#define PA0_RG_USB20_INTR_EN    (1u << 5)
#define PA5_RG_U2_HS_100U_U3_EN (1u << 11)
#define PA6_RG_U2_PHY_REV6      (3u << 30)
#define PA6_RG_U2_BC11_SW_EN    (1u << 23)
#define PA6_RG_U2_OTG_VBUSCMP_EN (1u << 20)
#define PA6_RG_U2_SQTH          0xfu
#define P2C_U2_GPIO_CTR_MSK     ((1u << 9) | (1u << 8))
#define P2C_FORCE_UART_EN       (1u << 26)
#define P2C_FORCE_DATAIN        (1u << 23)
#define P2C_FORCE_DM_PULLDOWN   (1u << 21)
#define P2C_FORCE_DP_PULLDOWN   (1u << 20)
#define P2C_FORCE_XCVRSEL       (1u << 19)
#define P2C_FORCE_SUSPENDM      (1u << 18)
#define P2C_FORCE_TERMSEL       (1u << 17)
#define P2C_RG_DATAIN           (0xfu << 10)
#define P2C_RG_DMPULLDOWN       (1u << 7)
#define P2C_RG_DPPULLDOWN       (1u << 6)
#define P2C_RG_XCVRSEL          (3u << 4)
#define P2C_RG_SUSPENDM         (1u << 3)
#define P2C_RG_TERMSEL          (1u << 2)
#define P2C_DTM0_PART_MASK      (P2C_FORCE_DATAIN | P2C_FORCE_DM_PULLDOWN | P2C_FORCE_DP_PULLDOWN | \
                                 P2C_FORCE_XCVRSEL | P2C_FORCE_SUSPENDM | P2C_FORCE_TERMSEL | \
                                 P2C_RG_DMPULLDOWN | P2C_RG_DPPULLDOWN | P2C_RG_TERMSEL)
#define P2C_RG_UART_EN          (1u << 16)
#define P2C_FORCE_IDDIG         (1u << 9)
#define P2C_FORCE_AVALID        (1u << 10)
#define P2C_FORCE_BVALID        (1u << 11)
#define P2C_FORCE_SESSEND       (1u << 12)
#define P2C_FORCE_VBUSVALID     (1u << 13)
#define P2C_RG_BVALID           (1u << 3)
#define P2C_RG_VBUSVALID        (1u << 5)
#define P2C_RG_SESSEND          (1u << 4)
#define P2C_RG_AVALID           (1u << 2)
#define P2C_RG_IDDIG            (1u << 1)

#define EP_BULK_SIZE            512

static inline uint8_t mu_rb(uint32_t o) { return *(volatile uint8_t *)(uintptr_t)(MUSB_PHYS + o); }
static inline uint16_t mu_rw(uint32_t o) { return *(volatile uint16_t *)(uintptr_t)(MUSB_PHYS + o); }
static inline uint32_t mu_rl(uint32_t o) { return *(volatile uint32_t *)(uintptr_t)(MUSB_PHYS + o); }
static inline void mu_wb(uint32_t o, uint8_t v) { *(volatile uint8_t *)(uintptr_t)(MUSB_PHYS + o) = v; }
static inline void mu_ww(uint32_t o, uint16_t v) { *(volatile uint16_t *)(uintptr_t)(MUSB_PHYS + o) = v; }
static inline void mu_wl(uint32_t o, uint32_t v) { *(volatile uint32_t *)(uintptr_t)(MUSB_PHYS + o) = v; }
static inline uint32_t phy_rl(uint32_t o) { return *(volatile uint32_t *)(uintptr_t)(U2COM + o); }
static inline void phy_wl(uint32_t o, uint32_t v) { *(volatile uint32_t *)(uintptr_t)(U2COM + o) = v; }

static void
mu_udelay(uint64_t us)
{
	uint64_t f = READ_SYSREG(CNTFRQ_EL0), t = READ_SYSREG(CNTVCT_EL0);

	while (READ_SYSREG(CNTVCT_EL0) - t < us * f / 1000000) {
	}
}

/* ---- the memory space map: MMIO the firmware did not map ---------------------------------------------- */

typedef struct {
	efi_table_header hdr;
	efi_status (EFIAPI *add_memory_space)(uint32_t type, uint64_t base, uint64_t length, uint64_t capabilities);
	void *allocate_memory_space, *free_memory_space, *remove_memory_space, *get_memory_space_descriptor;
	efi_status (EFIAPI *set_memory_space_attributes)(uint64_t base, uint64_t length, uint64_t attributes);
} efi_dxe_services;

#define EFI_DXE_SERVICES_GUID   { 0x05ad34ba, 0x6f02, 0x4214, { 0x95, 0x2e, 0x4d, 0xa0, 0x39, 0x8e, 0x2b, 0xb9 } }
#define EFI_GCD_MEMORY_MMIO     3
#define EFI_MEMORY_UC_ATTR      0x1ULL

static int
mu_map_mmio(uint64_t base, uint64_t length, const char *what)
{
	static const efi_guid guid = EFI_DXE_SERVICES_GUID;
	efi_dxe_services *dxe = NULL;
	efi_status added, set;

	for (uint64_t i = 0; i < ST->nr_tables; i++) {
		if (memcmp(&ST->tables[i].guid, &guid, sizeof(guid)) == 0) {
			dxe = ST->tables[i].table;
		}
	}
	if (dxe == NULL) {
		print("usb: no DXE services table: %s cannot be mapped\n", what);
		return 0;
	}
	added = dxe->add_memory_space(EFI_GCD_MEMORY_MMIO, base, length, EFI_MEMORY_UC_ATTR);
	set = dxe->set_memory_space_attributes(base, length, EFI_MEMORY_UC_ATTR);
	print("usb: %s (%x, %x bytes) as uncached MMIO: added %x, attributes set %x\n", what, base, length,
	    (uint64_t)added, (uint64_t)set);
	return !EFI_ERROR(set);
}

/* ---- the protocol's state -------------------------------------------------------------------------------- */

struct mu_xfer {
	uint8_t *buf;
	uint64_t len, done;
	int active;
	int last_packet;                /* (IN) the last packet is in the FIFO; complete when the FIFO empties */
};

static const usb_device_descriptor_set *mu_set;
static struct mu_xfer mu_in, mu_out;
static int mu_configured, mu_address_pending, mu_hs;
static uint8_t mu_address;
static uint32_t mu_resets, mu_setups;

#define MU_EVENTS 8
static struct { uint32_t msg; usb_device_event_data data; } mu_events[MU_EVENTS];
static unsigned mu_ev_in, mu_ev_out;

static void
mu_event(uint32_t msg, usb_device_event_data *data)
{
	if (mu_ev_in - mu_ev_out == MU_EVENTS) {
		return;                 /* (cannot happen with one transfer per endpoint and a state change or two) */
	}
	mu_events[mu_ev_in % MU_EVENTS].msg = msg;
	mu_events[mu_ev_in % MU_EVENTS].data = *data;
	mu_ev_in++;
}

static void
mu_state(int connected)
{
	usb_device_event_data d;

	memset(&d, 0, sizeof(d));
	d.device_state = connected ? UsbDeviceStateConnected : UsbDeviceStateDisconnected;
	mu_event(UsbDeviceEventDeviceStateChange, &d);
}

static void
mu_done(uint8_t endpoint, struct mu_xfer *x, uint32_t status)
{
	usb_device_event_data d;

	memset(&d, 0, sizeof(d));
	d.transfer.status = status;
	d.transfer.endpoint_index = endpoint;
	d.transfer.bytes_completed = x->done;
	d.transfer.data_buffer = x->buf;
	x->active = 0;
	mu_event(UsbDeviceEventTransferNotification, &d);
}

/* ---- FIFOs ----------------------------------------------------------------------------------------------- */

static void
mu_fifo_read(unsigned ep, uint8_t *to, unsigned n)
{
	unsigned i = 0;

	if (((uintptr_t)to & 3) == 0) {
		for (; i + 4 <= n; i += 4) {
			*(uint32_t *)(to + i) = mu_rl(M_FIFO(ep));
		}
	}
	for (; i < n; i++) {
		to[i] = mu_rb(M_FIFO(ep));
	}
}

static void
mu_fifo_write(unsigned ep, const uint8_t *from, unsigned n)
{
	unsigned i = 0;

	if (((uintptr_t)from & 3) == 0) {
		for (; i + 4 <= n; i += 4) {
			mu_wl(M_FIFO(ep), *(const uint32_t *)(from + i));
		}
	}
	for (; i < n; i++) {
		mu_wb(M_FIFO(ep), from[i]);
	}
}

/* ---- endpoint 1: bulk IN and OUT, 512 bytes, in the FIFO RAM after endpoint 0's 64 ----------------------- */

static void
mu_bulk_setup(void)
{
	mu_wb(M_INDEX, 1);
	mu_wb(M_TXFIFOSZ, 6);                           /* 8 << 6 = 512, single-buffered */
	mu_ww(M_TXFIFOADD, 64 >> 3);
	mu_wb(M_RXFIFOSZ, 6);
	mu_ww(M_RXFIFOADD, (64 + EP_BULK_SIZE) >> 3);
	mu_ww(M_TXMAXP, EP_BULK_SIZE);
	mu_ww(M_RXMAXP, EP_BULK_SIZE);
	mu_ww(M_TXCSR, TXCSR_MODE | TXCSR_FLUSHFIFO | TXCSR_CLRDATATOG);
	mu_ww(M_TXCSR, TXCSR_MODE | TXCSR_FLUSHFIFO);
	mu_ww(M_RXCSR, RXCSR_FLUSHFIFO | RXCSR_CLRDATATOG);
	mu_ww(M_RXCSR, RXCSR_FLUSHFIFO);
	mu_ww(M_INTRTXE, 0x3);                          /* endpoints 0 and 1 */
	mu_ww(M_INTRRXE, 0x2);
}

static void
mu_bulk_cancel(void)
{
	if (mu_in.active) {
		mu_done(0x81, &mu_in, UsbDeviceTransferStatusCancelled);
	}
	if (mu_out.active) {
		mu_done(0x01, &mu_out, UsbDeviceTransferStatusCancelled);
	}
}

static void
mu_bulk_poll(void)
{
	uint16_t csr;

	mu_wb(M_INDEX, 1);
	if (mu_out.active) {
		csr = mu_rw(M_RXCSR);
		if (csr & RXCSR_SENTSTALL) {
			mu_ww(M_RXCSR, csr & ~RXCSR_SENTSTALL);
		}
		if (csr & RXCSR_RXPKTRDY) {
			unsigned n = mu_rw(M_RXCOUNT), room = (unsigned)(mu_out.len - mu_out.done);

			mu_fifo_read(1, mu_out.buf + mu_out.done, n < room ? n : room);
			mu_out.done += n < room ? n : room;
			mu_ww(M_RXCSR, csr & ~RXCSR_RXPKTRDY);
			if (n < EP_BULK_SIZE || mu_out.done >= mu_out.len) {
				mu_done(0x01, &mu_out, UsbDeviceTransferStatusCompleteOK);
			}
		}
	}
	if (mu_in.active) {
		csr = mu_rw(M_TXCSR);
		if (csr & TXCSR_SENTSTALL) {
			mu_ww(M_TXCSR, csr & ~TXCSR_SENTSTALL);
		}
		if (!(csr & (TXCSR_TXPKTRDY | TXCSR_FIFONOTEMPTY))) {
			if (mu_in.last_packet) {
				mu_done(0x81, &mu_in, UsbDeviceTransferStatusCompleteOK);
			} else {
				unsigned n = mu_in.len - mu_in.done < EP_BULK_SIZE ? (unsigned)(mu_in.len - mu_in.done) : EP_BULK_SIZE;

				mu_fifo_write(1, mu_in.buf + mu_in.done, n);
				mu_in.done += n;
				mu_ww(M_TXCSR, (uint16_t)(TXCSR_MODE | TXCSR_TXPKTRDY));
				/* (a transfer that ends on a whole packet gets no zero-length one: fastboot's host side asks
				 * for the exact length it was told) */
				mu_in.last_packet = mu_in.done >= mu_in.len;
			}
		}
	}
}

/* ---- endpoint 0 ------------------------------------------------------------------------------------------ */

static void
mu_ep0_in(const void *data, unsigned length, unsigned asked)
{
	unsigned n = length < asked ? length : asked;
	unsigned spin = 100000;

	mu_ww(M_CSR0, CSR0_SVDRXPKTRDY);
	while ((mu_rw(M_CSR0) & CSR0_RXPKTRDY) && spin--) {
	}
	if (n > 64) {
		n = 64;                 /* (every descriptor here fits one packet) */
	}
	mu_fifo_write(0, data, n);
	mu_ww(M_CSR0, CSR0_TXPKTRDY | CSR0_DATAEND);
}

static void
mu_ep0_ack(void)
{
	mu_ww(M_CSR0, CSR0_SVDRXPKTRDY | CSR0_DATAEND);
}

static void
mu_ep0_stall(void)
{
	mu_ww(M_CSR0, CSR0_SVDRXPKTRDY | CSR0_SENDSTALL);
}

static void
mu_setup(const uint8_t *s)
{
	uint8_t type = s[0], request = s[1];
	uint16_t value = (uint16_t)(s[2] | s[3] << 8), length = (uint16_t)(s[6] | s[7] << 8);
	static const uint8_t zero2[2] = { 0, 0 };
	static uint8_t config_value;

	mu_setups++;
	if ((type & 0x60) != 0) {                       /* not a standard request */
		mu_ep0_stall();
		return;
	}
	switch (request) {
	case 6: {                                       /* GET_DESCRIPTOR */
		const uint8_t *d = NULL;
		unsigned dl = 0, index = value & 0xff;

		switch (value >> 8) {
		case 1:
			d = mu_set->device_descriptor;
			dl = d[0];
			break;
		case 2:
			d = mu_set->descriptors[0];
			dl = (unsigned)(d[2] | d[3] << 8);
			break;
		case 3:
			if (index < mu_set->string_count) {
				d = mu_set->strings[index];
				dl = d[0];
			}
			break;
		case 6:
			d = mu_set->device_qualifier;
			dl = d != NULL ? d[0] : 0;
			break;
		case 15:
			d = mu_set->bos;
			dl = d != NULL ? (unsigned)(d[2] | d[3] << 8) : 0;
			break;
		}
		if (d == NULL || dl == 0) {
			mu_ep0_stall();
		} else {
			mu_ep0_in(d, dl, length);
		}
		break;
	}
	case 5:                                         /* SET_ADDRESS: in FADDR after the status stage */
		mu_address = (uint8_t)(value & 0x7f);
		mu_address_pending = 1;
		mu_ep0_ack();
		break;
	case 9:                                         /* SET_CONFIGURATION */
		config_value = (uint8_t)value;
		mu_ep0_ack();
		mu_bulk_cancel();
		mu_bulk_setup();
		if (value != 0 && !mu_configured) {
			mu_configured = 1;
			mu_hs = (mu_rb(M_POWER) & POWER_HSMODE) != 0;
			print("usb: configured (%s speed, address %d, %d setup packets)\n", mu_hs ? "high" : "full",
			    (uint64_t)mu_address, (uint64_t)mu_setups);
			mu_state(1);
		} else if (value == 0 && mu_configured) {
			mu_configured = 0;
			mu_state(0);
		}
		break;
	case 8:                                         /* GET_CONFIGURATION */
		mu_ep0_in(&config_value, 1, length);
		break;
	case 0:                                         /* GET_STATUS */
		mu_ep0_in(zero2, 2, length);
		break;
	case 1:                                         /* CLEAR_FEATURE (an endpoint's halt): its toggle reset */
	case 11:                                        /* SET_INTERFACE */
		if ((type & 0x1f) == 2 || request == 11) {
			mu_wb(M_INDEX, 1);
			mu_ww(M_TXCSR, TXCSR_MODE | TXCSR_CLRDATATOG);
			mu_ww(M_RXCSR, RXCSR_CLRDATATOG);
			mu_wb(M_INDEX, 0);
		}
		mu_ep0_ack();
		break;
	case 3:                                         /* SET_FEATURE (remote wake-up, test mode): nothing */
		mu_ep0_ack();
		break;
	default:
		mu_ep0_stall();
		break;
	}
}

static void
mu_ep0_poll(void)
{
	uint16_t csr;
	uint8_t setup[8];

	mu_wb(M_INDEX, 0);
	csr = mu_rw(M_CSR0);
	if (csr & CSR0_SENTSTALL) {
		mu_ww(M_CSR0, csr & ~CSR0_SENTSTALL);
	}
	if (csr & CSR0_SETUPEND) {
		mu_ww(M_CSR0, CSR0_SVDSETUPEND);
	}
	if (csr & CSR0_RXPKTRDY) {
		if (mu_rw(M_RXCOUNT) == 8) {
			mu_fifo_read(0, setup, 8);
			mu_setup(setup);
		} else {
			mu_ww(M_CSR0, CSR0_SVDRXPKTRDY);       /* (no OUT data stage is ever asked for here) */
		}
	}
}

/* ---- the protocol ---------------------------------------------------------------------------------------- */

static efi_status
mu_send(uint8_t endpoint, uint64_t size, void *buffer)
{
	struct mu_xfer *x = endpoint == 0x81 ? &mu_in : endpoint == 0x01 ? &mu_out : NULL;

	if (x == NULL || x->active || !mu_configured) {
		return EFI_INVALID_PARAMETER;
	}
	x->buf = buffer;
	x->len = size;
	x->done = 0;
	x->last_packet = 0;
	x->active = 1;
	mu_bulk_poll();
	return EFI_SUCCESS;
}

static void mu_report(void);

static efi_status EFIAPI
mu_handle_event(uint32_t *event, uint64_t *size, usb_device_event_data *data)
{
	static uint64_t last_report;
	static unsigned reports;
	/*
	 * MediaTek's MUSB clears its interrupt statuses by writing the bits back (W1C: musb_core.c's
	 * read_clear_generic_interrupt), not by reading them as Mentor's does. Run of 31 October 12:16, before
	 * this: the host's first bus reset stayed set, every pass took it for a new one (12 million in a minute),
	 * cleared the address SET_ADDRESS had given, and the host gave up after 6 setup packets.
	 */
	uint8_t usb = mu_rb(M_INTRUSB) & mu_rb(M_INTRUSBE);
	uint16_t tx = mu_rw(M_INTRTX) & mu_rw(M_INTRTXE), rx = mu_rw(M_INTRRX) & mu_rw(M_INTRRXE);

	if (rx != 0) {
		mu_ww(M_INTRRX, rx);
	}
	if (tx != 0) {
		mu_ww(M_INTRTX, tx);
	}
	if (usb != 0) {
		mu_wb(M_INTRUSB, usb);
	}

	(void)rx;
	/*
	 * SET_ADDRESS's status stage is answered with the old address, 0; the new one goes into FADDR on the
	 * endpoint-0 interrupt that ends that stage, as musb_g_ep0_irq does it (the flag was set on an earlier pass,
	 * so this bit is a later event than the request's own)
	 */
	if (mu_address_pending && (tx & 1)) {
		mu_wb(M_FADDR, mu_address);
		mu_address_pending = 0;
	}
	if (usb & INTR_RESET) {
		mu_resets++;
		mu_ww(M_INTRTXE, 0x1);                  /* (as after mu_start: endpoint 0; endpoint 1 when configured) */
		mu_ww(M_INTRRXE, 0);
		mu_wb(M_INTRUSBE, INTR_SUSPEND | INTR_RESUME | INTR_RESET | INTR_DISCONNECT);
		mu_wb(M_FADDR, 0);
		mu_address = 0;
		mu_address_pending = 0;
		mu_bulk_cancel();
		if (mu_configured) {
			mu_configured = 0;
			mu_state(0);
		}
	}
	if (usb & INTR_DISCONNECT) {
		mu_bulk_cancel();
		if (mu_configured) {
			mu_configured = 0;
			mu_state(0);
		}
	}
	/* the registers are looked at whatever the interrupt bits said: polling does not lose a packet that way */
	mu_ep0_poll();
	if (mu_configured) {
		mu_bulk_poll();
	}
	mu_wb(M_INDEX, 0);
	/* not enumerated yet: how far it got, every 5 s for the first minute (the log is ramoops: it survives) */
	if (!mu_configured && reports < 12 && READ_SYSREG(CNTVCT_EL0) - last_report > 5 * READ_SYSREG(CNTFRQ_EL0)) {
		if (last_report != 0) {
			reports++;
			mu_report();
		}
		last_report = READ_SYSREG(CNTVCT_EL0);
	}
	if (mu_ev_out != mu_ev_in) {
		*event = mu_events[mu_ev_out % MU_EVENTS].msg;
		*data = mu_events[mu_ev_out % MU_EVENTS].data;
		*size = sizeof(*data);
		mu_ev_out++;
	} else {
		*event = UsbDeviceEventNoEvent;
		*size = 0;
	}
	return EFI_SUCCESS;
}

static efi_status EFIAPI
mu_allocate(uint64_t size, void **buffer)
{
	uint64_t pages = (size + 4095) / 4096, address = 0xffffffffULL;

	/* below 4 GB: the kernel's window is claimed above it, and these stay in use while it runs */
	if (EFI_ERROR(BS->allocate_pages(1 /* AllocateMaxAddress */, 2 /* EfiLoaderData */, pages, &address))) {
		return EFI_OUT_OF_RESOURCES;
	}
	*buffer = (void *)(uintptr_t)address;
	return EFI_SUCCESS;
}

static usb_device_protocol mu_protocol;

/* The PHY into device mode and the core soft-connected; 1 if it is up (the host enumerates it from here on). */
static int
mu_start(const usb_device_descriptor_set *set)
{
	uint32_t t, gates;

	if (!mu_map_mmio(MUSB_PHYS, 0x10000, "the MUSB") || !mu_map_mmio(TPHY_PHYS, 0x10000, "the T-PHY")) {
		return 0;
	}
	gates = *(volatile uint32_t *)(uintptr_t)0x100010acULL;        /* infracfg_ao CG 2 status */
	if (gates & (1u << 1)) {
		*(volatile uint32_t *)(uintptr_t)0x100010a8ULL = 1u << 1;  /* CG 2 CLR: ifrao_ssusb on */
		mu_udelay(10);
	}
	print("usb: MediaTek MUSB: CG 2 %x (ssusb %s), POWER %x DEVCTL %x, PHY DTM0 %x DTM1 %x\n", (uint64_t)gates,
	    (gates & 2) ? "was off, turned on" : "on", (uint64_t)mu_rb(M_POWER), (uint64_t)mu_rb(M_DEVCTL),
	    (uint64_t)phy_rl(U3P_U2PHYDTM0), (uint64_t)phy_rl(U3P_U2PHYDTM1));

	/* disconnected first, so that a host that saw LK's fastboot sees a new device */
	mu_wb(M_POWER, mu_rb(M_POWER) & ~POWER_SOFTCONN);
	mu_udelay(20000);

	/* u2_phy_instance_init */
	t = phy_rl(U3P_U2PHYDTM0);
	t &= ~(P2C_FORCE_UART_EN | P2C_FORCE_SUSPENDM);
	t = (t & ~(P2C_RG_XCVRSEL | P2C_RG_DATAIN)) | (1u << 4);       /* XCVRSEL 1, DATAIN 0 */
	phy_wl(U3P_U2PHYDTM0, t);
	phy_wl(U3P_U2PHYDTM1, phy_rl(U3P_U2PHYDTM1) & ~P2C_RG_UART_EN);
	phy_wl(U3P_USBPHYACR0, phy_rl(U3P_USBPHYACR0) | PA0_RG_USB20_INTR_EN);
	phy_wl(U3P_USBPHYACR5, phy_rl(U3P_USBPHYACR5) & ~PA5_RG_U2_HS_100U_U3_EN);
	phy_wl(U3P_U2PHYACR4, phy_rl(U3P_U2PHYACR4) & ~P2C_U2_GPIO_CTR_MSK);
	t = phy_rl(U3P_USBPHYACR6);
	t &= ~(PA6_RG_U2_BC11_SW_EN | PA6_RG_U2_SQTH);
	t |= 2;                                                        /* SQTH 2 */
	phy_wl(U3P_USBPHYACR6, t);
	/* u2_phy_instance_power_on */
	phy_wl(U3P_U2PHYDTM0, phy_rl(U3P_U2PHYDTM0) | P2C_FORCE_SUSPENDM);
	phy_wl(U3P_U2PHYDTM0, phy_rl(U3P_U2PHYDTM0) & ~P2C_RG_SUSPENDM);
	phy_wl(U3P_U2PHYDTM0, phy_rl(U3P_U2PHYDTM0) | P2C_RG_SUSPENDM);
	mu_udelay(30);
	phy_wl(U3P_U2PHYDTM0, phy_rl(U3P_U2PHYDTM0) & ~P2C_FORCE_SUSPENDM);
	phy_wl(U3P_U2PHYDTM0, phy_rl(U3P_U2PHYDTM0) & ~P2C_RG_SUSPENDM);
	phy_wl(U3P_U2PHYDTM0, phy_rl(U3P_U2PHYDTM0) & ~P2C_FORCE_UART_EN);
	phy_wl(U3P_U2PHYDTM1, phy_rl(U3P_U2PHYDTM1) & ~P2C_RG_UART_EN);
	phy_wl(U3P_U2PHYACR4, phy_rl(U3P_U2PHYACR4) & ~P2C_U2_GPIO_CTR_MSK);
	phy_wl(U3P_U2PHYDTM0, phy_rl(U3P_U2PHYDTM0) & ~P2C_FORCE_SUSPENDM);
	phy_wl(U3P_U2PHYDTM0, phy_rl(U3P_U2PHYDTM0) & ~(P2C_RG_XCVRSEL | P2C_RG_DATAIN | P2C_DTM0_PART_MASK));
	phy_wl(U3P_USBPHYACR6, phy_rl(U3P_USBPHYACR6) & ~PA6_RG_U2_BC11_SW_EN);
	phy_wl(U3P_USBPHYACR6, phy_rl(U3P_USBPHYACR6) | PA6_RG_U2_OTG_VBUSCMP_EN);
	t = phy_rl(U3P_U2PHYDTM1);
	t |= P2C_RG_VBUSVALID | P2C_RG_AVALID;
	t &= ~P2C_RG_SESSEND;
	phy_wl(U3P_U2PHYDTM1, t);
	phy_wl(U3P_USBPHYACR6, (phy_rl(U3P_USBPHYACR6) & ~PA6_RG_U2_PHY_REV6) | (1u << 30));
	mu_udelay(800);
	/* u2_phy_instance_set_mode(PHY_MODE_USB_DEVICE): the ID pin forced high -- a peripheral */
	phy_wl(U3P_U2PHYDTM1, phy_rl(U3P_U2PHYDTM1) | P2C_FORCE_IDDIG | P2C_RG_IDDIG);
	/*
	 * ... and the session forced valid, as MediaTek's own device-mode bring-up does it (usb20 phy recover: DTM1
	 * |= 0x3e << 8, |= 0x2e: VBUSVALID, BVALID, AVALID forced on and SESSEND off). Run of 31 October 12:10: with
	 * the values written but not their force bits the core was soft-connected (POWER 0x60) and stayed a B-device
	 * with no session (DEVCTL 0x80: VBUS below session end, SESSION 0) -- the pull-up is not applied without one,
	 * and the host saw nothing at all. Here VBUS reaches the charger, not the PHY's comparator.
	 */
	t = phy_rl(U3P_U2PHYDTM1);
	t |= P2C_FORCE_VBUSVALID | P2C_FORCE_SESSEND | P2C_FORCE_BVALID | P2C_FORCE_AVALID | P2C_FORCE_IDDIG;
	t |= P2C_RG_VBUSVALID | P2C_RG_BVALID | P2C_RG_AVALID | P2C_RG_IDDIG;
	t &= ~P2C_RG_SESSEND;
	phy_wl(U3P_U2PHYDTM1, t);
	mu_udelay(1000);

	/* the core: interrupts as statuses only (polled), endpoint 0, then the pull-up at high speed */
	mu_set = set;
	mu_wl(M_L1INTM, 0);
	mu_ww(M_INTRTXE, 0x1);
	mu_ww(M_INTRRXE, 0);
	mu_wb(M_INTRUSBE, INTR_SUSPEND | INTR_RESUME | INTR_RESET | INTR_DISCONNECT);
	mu_ww(M_INTRRX, 0xffff);                        /* (W1C, as musb_core.c clears them at its start) */
	mu_ww(M_INTRTX, 0xffff);
	mu_wb(M_INTRUSB, 0xef);
	mu_wb(M_FADDR, 0);
	mu_wb(M_INDEX, 0);
	mu_ww(M_CSR0, CSR0_FLUSHFIFO);
	mu_wb(M_DEVCTL, mu_rb(M_DEVCTL) | 0x01);       /* a B-device's session (MUSB_DEVCTL_SESSION) */
	mu_udelay(1000);
	mu_wb(M_POWER, POWER_SOFTCONN | POWER_HSENAB);
	mu_udelay(1000);
	print("usb: soft-connected: POWER %x DEVCTL %x, PHY DTM0 %x DTM1 %x ACR6 %x\n", (uint64_t)mu_rb(M_POWER),
	    (uint64_t)mu_rb(M_DEVCTL), (uint64_t)phy_rl(U3P_U2PHYDTM0), (uint64_t)phy_rl(U3P_U2PHYDTM1),
	    (uint64_t)phy_rl(U3P_USBPHYACR6));

	memset(&mu_protocol, 0, sizeof(mu_protocol));
	mu_protocol.send = mu_send;
	mu_protocol.handle_event = mu_handle_event;
	mu_protocol.allocate_transfer_buffer = mu_allocate;
	return 1;
}

/* For the log: how enumeration went, when it did not. */
static void
mu_report(void)
{
	print("usb: %d bus reset(s), %d setup packet(s), address %d, %s; POWER %x DEVCTL %x\n", (uint64_t)mu_resets,
	    (uint64_t)mu_setups, (uint64_t)mu_address, mu_configured ? "configured" : "NOT configured",
	    (uint64_t)mu_rb(M_POWER), (uint64_t)mu_rb(M_DEVCTL));
}
