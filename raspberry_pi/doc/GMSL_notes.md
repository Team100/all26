# Notes about the GMSL camera

See v4l2_camera.py.

log into it

```
pi@camera31:~$ v4l2-ctl --list-devices
pispbe (platform:1000880000.pisp_be):
	/dev/video20
	/dev/video21
	/dev/video22
	/dev/video23
	/dev/video24
	/dev/video25
	/dev/video26
	/dev/video27
	/dev/video28
	/dev/video29
	/dev/video30
	/dev/video31
	/dev/video32
	/dev/video33
	/dev/video34
	/dev/video35
	/dev/media0
	/dev/media2

rp1-cfe (platform:1f00128000.csi):
	/dev/video0
	/dev/video1
	/dev/video2
	/dev/video3
	/dev/video4
	/dev/video5
	/dev/video6
	/dev/video7
	/dev/media1

rpi-hevc-dec (platform:rpi-hevc-dec):
	/dev/video19
	/dev/media3
```

I think video0 is the right one.

```
pi@camera31:~$ v4l2-ctl --all
Driver Info:
	Driver name      : rp1-cfe
	Card type        : rp1-cfe
	Bus info         : platform:1f00128000.csi
	Driver version   : 6.18.50
	Capabilities     : 0xaca00001
		Video Capture
		Metadata Capture
		Metadata Output
		I/O MC
		Streaming
		Extended Pix Format
		Device Capabilities
	Device Caps      : 0x24a00001
		Video Capture
		Metadata Capture
		I/O MC
		Streaming
		Extended Pix Format
Media Driver Info:
	Driver name      : rp1-cfe
	Model            : rp1-cfe
	Serial           : 
	Bus info         : platform:1f00128000.csi
	Media version    : 6.18.50
	Hardware revision: 0x00114666 (1132134)
	Driver version   : 6.18.50
Interface Info:
	ID               : 0x03000016
	Type             : V4L Video
Entity Info:
	ID               : 0x00000014 (20)
	Name             : rp1-cfe-csi2_ch0
	Function         : V4L2 I/O
	Pad 0x01000015   : 0: Sink, Must Connect
	  Link 0x02000036: from remote pad 0x1000006 of entity 'csi2' (Video Interface Bridge): Data
Priority: 2
Video input : 0 (rp1-cfe-csi2_ch0: ok)
Format Video Capture:
	Width/Height      : 640/480
	Pixel Format      : 'pBAA' (10-bit Bayer BGBG/GRGR Packed)
	Field             : None
	Bytes per Line    : 800
	Size Image        : 384000
	Colorspace        : Default
	Transfer Function : Default (maps to Rec. 709)
	YCbCr/HSV Encoding: Default (maps to ITU-R 601)
	Quantization      : Default (maps to Full Range)
	Flags             : 
Format Metadata Capture:
	Sample Format   : 'SENS' (Sensor Ancillary Metadata)
	Buffer Size     : 16384
```

note the strange format: 640x480, pBAA

I found the waveshare script:

```
pi@camera31:~$ ws_camera_preview.sh --csi1 ISX031-GMSL-Camera-A:2ch
[INFO] configure csi1 sensor=ISX031-GMSL-Camera-A channel=2ch video0=/dev/video0 video2=/dev/video2
[INFO] csi1 media1 sensor='gmsl-2mp-camera-a 11-001a'
[INFO] csi1 format=UYVY8_1X16/1920x1536 channels=2ch
[INFO] csi1 video ch0=/dev/video0 ch2=/dev/video2
```

this is wrong, try again

```
pi@camera31:~$ ws_camera_preview.sh --csi1 GMSL-2MP-Camera-A:1ch
[INFO] configure csi1 sensor=GMSL-2MP-Camera-A channel=1ch video0=/dev/video0 video2=/dev/video2
[INFO] csi1 media1 sensor='gmsl-2mp-camera-a 11-001a'
[INFO] csi1 format=UYVY8_1X16/1920x1080 channels=1ch
[INFO] csi1 video ch0=/dev/video0 ch2=/dev/video2
```

ok, that produced *something* using video0.


i discovered media-ctl:

```
pi@camera31:~$ media-ctl -p
Media controller API version 6.18.50

Media device information
------------------------
driver          pispbe
model           pispbe
serial          
bus info        platform:1000880000.pisp_be
hw revision     0x2252700
driver version  6.18.50

Device topology
- entity 1: pispbe (8 pads, 8 links, 0 routes)
            type V4L2 subdev subtype Unknown flags 0
	pad0: SINK
		<- "pispbe-input":0 [ENABLED,IMMUTABLE]
	pad1: SINK
		<- "pispbe-tdn_input":0 [ENABLED,IMMUTABLE]
	pad2: SINK
		<- "pispbe-stitch_input":0 [ENABLED,IMMUTABLE]
	pad3: SOURCE
		-> "pispbe-output0":0 [ENABLED,IMMUTABLE]
	pad4: SOURCE
		-> "pispbe-output1":0 [ENABLED,IMMUTABLE]
	pad5: SOURCE
		-> "pispbe-tdn_output":0 [ENABLED,IMMUTABLE]
	pad6: SOURCE
		-> "pispbe-stitch_output":0 [ENABLED,IMMUTABLE]
	pad7: SINK
		<- "pispbe-config":0 [ENABLED,IMMUTABLE]

- entity 10: pispbe-input (1 pad, 1 link)
             type Node subtype V4L flags 0
             device node name /dev/video20
	pad0: SOURCE
		-> "pispbe":0 [ENABLED,IMMUTABLE]

- entity 16: pispbe-tdn_input (1 pad, 1 link)
             type Node subtype V4L flags 0
             device node name /dev/video21
	pad0: SOURCE
		-> "pispbe":1 [ENABLED,IMMUTABLE]

- entity 22: pispbe-stitch_input (1 pad, 1 link)
             type Node subtype V4L flags 0
             device node name /dev/video22
	pad0: SOURCE
		-> "pispbe":2 [ENABLED,IMMUTABLE]

- entity 28: pispbe-output0 (1 pad, 1 link)
             type Node subtype V4L flags 0
             device node name /dev/video23
	pad0: SINK
		<- "pispbe":3 [ENABLED,IMMUTABLE]

- entity 34: pispbe-output1 (1 pad, 1 link)
             type Node subtype V4L flags 0
             device node name /dev/video24
	pad0: SINK
		<- "pispbe":4 [ENABLED,IMMUTABLE]

- entity 40: pispbe-tdn_output (1 pad, 1 link)
             type Node subtype V4L flags 0
             device node name /dev/video25
	pad0: SINK
		<- "pispbe":5 [ENABLED,IMMUTABLE]

- entity 46: pispbe-stitch_output (1 pad, 1 link)
             type Node subtype V4L flags 0
             device node name /dev/video26
	pad0: SINK
		<- "pispbe":6 [ENABLED,IMMUTABLE]

- entity 52: pispbe-config (1 pad, 1 link)
             type Node subtype V4L flags 0
             device node name /dev/video27
	pad0: SOURCE
		-> "pispbe":7 [ENABLED,IMMUTABLE]


```

i found dave's overlay:

```
cat /boot/firmware/config.txt

dtoverlay=gmsl-2mp-camera-a,sensor-type=GMSL_1CH
camera_auto_detect=0
```

in the waveshare script, there's this
```
pi@camera31:~$ less /usr/bin/ws_camera_preview.sh 

...

      GMSL-2MP-Camera-A)
            sensor_width=1920
            sensor_height=1080
            sensor_media_fmt=UYVY8_1X16
            gst_video_fmt=UYVY
            preview_width=640
            preview_height=360

```

this should work, but doesn't.
```
gst-launch-1.0 v4l2src device=/dev/video0 ! fpsdisplaysink^C
```


I power cycled the pi and it didn't come back up in the right state.

I looked through `ws_camera_ctrl.sh`.  what's it do?

it appears to be a wrapper around `media-ctl` and `v4l2-ctl`

the "media format" is used for media-ctl fmt argument, not the
v4l2-ctl pixelformat argument, which is always UYVY.

it seems to want us to use "media format" of `UYVY8_1X16`

to find the "media number" it looks through

/sys/devices/platform/axi/1000120000.pcie/1f00110000.csi/

and

/sys/devices/platform/axi/1000120000.pcie/1f00128000.csi/

to find the directory called "media0" or "media1" or whatever,
and takes the number out of that -- it's "0" for us, which
corresponds to /dev/video0

then it runs media-ctl -d 0 -p

which produces the pipeline topology

it extracts the sensor entity, which for us appears
to be `gmsl-2mp-camera-a 11-001a`

it also extracts the video node, by looking for what is
associated with `rp1-cfe-csi2_ch0` which for us is
`/dev/video0`

then it does some actions:


// reset everything

media-ctl -r -d 0

// set up a link (flag 1 means 'active')

media-ctl -d 0 -l 'csi2':4 -> 'rp1-cfe-csi2_ch0':0 [1]

// set up pad csi2:0

media-ctl -d 0 -V 'csi2':0 [fmt:UYVY8_1X16/1920x1080 field:none colorspace:smpte170m]

// set up pad csi2:1

media-ctl -d 0 -V 'csi2':1 [fmt:UYVY8_1X16/1920x1080 field:none colorspace:smpte170m]

// set up pad csi2:2

media-ctl -d 0 -V 'csi2':2 [fmt:UYVY8_1X16/1920x1080 field:none colorspace:smpte170m]

// set up pad gmsl..

media-ctl -d 0 -V 'gmsl-2mp-camera-a 11-001a':0 [fmt:UYVY8_1X16/1920x1080 field:none colorspace:smpte170m]

// ??

v4l2-ctl --device=/dev/video0 --set-fmt-video=width="1920",height="1080",pixelformat=UYVY

at the moment, all three pads in the camera are enabled with sizes that look fine,
and it seems wired correctly, e.g.:

```
- entity 16: gmsl-2mp-camera-a 11-001a (3 pads, 3 links, 0 routes)
             type V4L2 subdev subtype Sensor flags 0
             device node name /dev/v4l-subdev2
        pad0: SOURCE
                [stream:0 fmt:UYVY8_1X16/1920x1080 field:none]
                -> "csi2":0 [ENABLED,IMMUTABLE]
```

but the csi2 pad0 doesn't have the right format.

```
- entity 1: csi2 (8 pads, 10 links, 0 routes)
            type V4L2 subdev subtype Unknown flags 0
            device node name /dev/v4l-subdev0
        pad0: SINK
                [stream:0 fmt:SRGGB10_1X10/640x480 field:none colorspace:raw xfer:none ycbcr:601 quantization:full-range]
                <- "gmsl-2mp-camera-a 11-001a":0 [ENABLED,IMMUTABLE]
```

hm

so try running it

```
pi@camera31:~$  ws_camera_ctrl.sh csi1 1ch 1920 1080 UYVY8_1X16 /dev/video0
[INFO] csi1 media0 sensor='gmsl-2mp-camera-a 11-001a'
[INFO] csi1 format=UYVY8_1X16/1920x1080 channels=1ch
[INFO] csi1 video ch0=/dev/video0 ch2=/dev/video2
```

this appears to set the formats in csi2 to the correct formats:

```
- entity 1: csi2 (8 pads, 10 links, 0 routes)
            type V4L2 subdev subtype Unknown flags 0
            device node name /dev/v4l-subdev0
        pad0: SINK
                [stream:0 fmt:UYVY8_1X16/1920x1080 field:none colorspace:smpte170m]
                <- "gmsl-2mp-camera-a 11-001a":0 [ENABLED,IMMUTABLE]
```

after that, the camera appears to work.

sooo, try running that in the camera initializer.

power cycle to see if it recovers correctly ... and it does!

so now we have a minimal working setup. it seems *very* motion-sensitive,
compared to the previous testing with global-shutter cameras.

I think the issue is simple blur, not rolling shutter effects.

reducing the `min_contrast` napa parameter seems to help a lot,
but at higher speed the rolling shutter effect becomes very obvious,
and it would have a severe effect on localization geometry if not 
corrected.
-----

exposure/blur setting...

there appear to be none.
```
pi@camera31:~$ v4l2-ctl -d /dev/video0 --list-ctrls
pi@camera31:~$ v4l2-ctl -d /dev/v4l-subdev0 --list-ctrls

```

can we twiddle i2c directly to control it?  i2c control isn't
enabled on the pi.  I could enable it, and then twiddle the 
appropriate register using `i2cset` (for one-byte payload)
or `i2ctransfer` (for two-byte payload), but i don't know the
registers.

the waveshare page for the camera

waveshare.com/gmsl-2mp-camera-a.htm

lists the i2c addr as 0x80 (8bit) and the serializer as Maxim MAX96717F.

I tried decompiling the overlay.

```
pi@camera31:~$ dtc -I dtb -O dts -o gmsl-2mp-camera-a.dts /boot/firmware/overlays/gmsl-2mp-camera-a.dtbo 
```

but didn't really learn anything.

