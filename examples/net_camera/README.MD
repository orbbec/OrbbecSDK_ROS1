# Net_camera

> This section describes how to use Femto Mega, Gemini 435Le and Gemini 335Le network cameras in OrbbecSDK_ROS.

## Femto Mega

### Parameter Introduction

Network device settings: default `enumerate_net_device` is set to true, which will automatically enumerate network devices.

If you do not want to automatically enumerate network devices,you can set `enumerate_net_device` to false, `ip_address` to the device's IP address, and `port` to the default value of 8090.

* `enumerate_net_device` : Enable automatically enumerate network devices.
* `ip_address` : Setting net device's IP address.
* `port` : Setting net device's port.Usually, you can set it to 8090.

## Single Net camera

If you need to run Gemini 435Le, you only need to replace [femto_mega.launch](../../launch/femto_mega.launch) in the run command with [gemini435_le.launch](../../launch/gemini435_le.launch)

For [femto_mega.launch](../../launch/femto_mega.launch) as an example:

### automatically enumerate network devices:

```bash
roslaunch orbbec_camera femto_mega.launch enumerate_net_device:=true
```

### Specify IP address to start the device:

Note:`ip_address` needs to be changed to the IP address of the device, here it is 192.168.1.10

```bash
roslaunch orbbec_camera femto_mega.launch enumerate_net_device:=false ip_address:=192.168.1.10 port:=8090
```

## Gemini 335Le

By default, the driver enumerates network devices. If you also specify an IP address, the driver selects the device with that IP address from the list.

To connect directly by IP address, set `enumerate_net_device` to `false` and specify both `ip_address` and `port`.

* `enumerate_net_device` : Enable automatic network device enumeration. The default is `true`.
* `ip_address` : Set the IP address of the device.
* `port` : Set the port of the device, usually `8090`.

## Single Net camera

For [gemini_330_series.launch](../../launch/gemini_330_series.launch) as an example:

### automatically enumerate network devices:

```bash
roslaunch orbbec_camera gemini_330_series.launch enumerate_net_device:=true
```

### Specify IP address to start the device:

Note:`ip_address` needs to be changed to the IP address of the device, here it is 192.168.1.10

```bash
roslaunch orbbec_camera gemini_330_series.launch enumerate_net_device:=true ip_address:=192.168.1.10 port:=8090
```

### Connect directly by IP address:

Replace `192.168.1.37` with the IP address of your camera.

```bash
roslaunch orbbec_camera gemini_330_series.launch enumerate_net_device:=false ip_address:=192.168.1.37 port:=8090
```

## Multi Net camera

For [multi_net_camera.launch](./multi_net_camera.launch) as an example:

```bash
roslaunch orbbec_camera multi_net_camera.launch
```

The `enumerate_net_device` setting applies to both cameras and defaults to `true`.
