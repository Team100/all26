# V4L2 Notes

The interface to V4L2 is `linuxpy`.

https://tiagocoutinho.github.io/linuxpy/user_guide/video/
  

To test the V4L2 camera, you can use loopback:


set up a loopback on video10:

```
sudo modprobe v4l2loopback video_nr=10 card_label="Test"
```

publish to it:

```
ffmpeg -loop 1 -re -i fuel.png -f v4l2 -pix_fmt yuv420p /dev/video10
```

remove it:
   
```
sudo modprobe -r v4l2loopback
```