/*
 * The Bluetooth controller as iOS looks for it in the registry (bsd/dev/hakios.bt.c makes it once emerald's MT6631 has
 * answered the six commands a host asks first). Ported from the Infinix Hot 20's (oosexgang/hakios-mt6768 ad65e1f,
 * kernel/iokit/Kernel/RedwoodBluetooth.cpp): MobileBluetooth's BTSessionAttachWithQueue -- the way BluetoothManager,
 * Settings' Bluetooth pane, gets to bluetoothd -- answers error 9, BluetoothManager.init returns nil and the switch
 * stays grey, unless IOServiceGetMatchingService finds a service named "marconi-bt" or, failing that, "bluetooth"
 * (an iPhone's device tree has one; this phone's controller is in CONNSYS). bluetoothd's FindLocalMacAddress reads
 * its address from the service's local-mac-address: Wi-Fi's, one up (never said).
 *
 * Built as part of hakios.wlan.cpp, which includes this file at its end (iokit/conf/files is xnu/hakios.patch's,
 * and a working tree made before does not take a new line of it).
 */
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>

class HakiosBluetooth : public IOService
{
	OSDeclareDefaultStructors(HakiosBluetooth);
};

OSDefineMetaClassAndStructors(HakiosBluetooth, IOService);

extern "C" bool HakiosBluetoothNode(void);
extern "C" void HakiosBluetoothAddress(const uint8_t * wifi);

static HakiosBluetooth * bluetoothNode;
static uint8_t bluetoothAddress[6];
static bool bluetoothHaveAddress;

static void
bluetoothPublishAddress(void)
{
	if (bluetoothNode != NULL && bluetoothHaveAddress) {
		OSData * data = OSData::withBytes(bluetoothAddress, 6);

		if (data != NULL) {
			bluetoothNode->setProperty("local-mac-address", data);        /* what bluetoothd's FindLocalMacAddress reads */
			data->release();
		}
	}
}

/* The Bluetooth address: the Wi-Fi radio's, one up (the way a phone's two addresses go). Emerald's Wi-Fi address is made at each boot. */
void
HakiosBluetoothAddress(const uint8_t * wifi)
{
	memcpy(bluetoothAddress, wifi, 6);
	bluetoothAddress[5] = (uint8_t)(bluetoothAddress[5] + 1);
	bluetoothHaveAddress = true;
	bluetoothPublishAddress();
}

bool
HakiosBluetoothNode(void)
{
	IOService * platform = IOService::getPlatform();
	HakiosBluetooth * made;

	if (bluetoothNode != NULL) {
		return true;
	}
	if (platform == NULL || (made = OSTypeAlloc(HakiosBluetooth)) == NULL) {
		return false;
	}
	if (!made->init() || !made->attach(platform)) {
		made->release();
		return false;
	}
	made->setName("bluetooth");
	if (!made->start(platform)) {
		made->detach(platform);
		made->release();
		return false;
	}
	made->registerService();
	bluetoothNode = made;
	bluetoothPublishAddress();
	IOLog("HakiosBluetooth: the service \"bluetooth\" is in the registry\n");
	return true;
}
