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

