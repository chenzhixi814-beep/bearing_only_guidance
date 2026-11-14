gst-launch-1.0 v4l2src device=/dev/video11   ! video/x-raw,format=NV12,width=1920,height=1080,framerate=50/1  ! mpph264enc bps=2000000 ! rtspclientsink location=rtsp://localhost:8554/vl 
