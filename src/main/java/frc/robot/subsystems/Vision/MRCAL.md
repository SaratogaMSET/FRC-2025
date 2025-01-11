Step1: Record a video with the camera trying to get the calibration image to all areas of the frame at different distances and skews
  - Use OBS studio and record raw footage. Make sure you choose the raw footage of the source to desired calibration resolution(input source settings). 
  And change the output video resolution 
  to match the desired calibration resolution(OBS general settings)
Step2: Split it into frames: `ffmpeg -i "$VIDEO_FILE" -vsync 0 "$IMAGEDIR"/output%04d.jpg`
Step3: Put those frames into a folder inside of the Ubuntu  WSL instance
Step4:  `sudo apt install mrcal libmrcal-dev python3-mrcal`
Step4.5: Install vnlog and feedgnuplot
Step5: Navigate into your folder with the images
Step6: `mrgingham --jobs 4 --gridn 14 '*.jpg' > corners.vnl `
Step7:
`< corners.vnl       \
  vnl-filter -p x,y | \
  feedgnuplot --domain --square --set 'xrange [0:1280] noextend' --set 'yrange [800:0] noextend'`
Step8: Check you have good frame coverage
Step9:Calculate your focal length(estimate)


Step10:

`mrcal-calibrate-cameras         \
  --corners-cache corners.vnl   \
  --lensmodel LENSMODEL_OPENCV8 \
  --focal 880 \
  --object-spacing 0.0127\
  --object-width-n 14           \
  '*.jpg'`

Step8: `mrcal-show-projection-uncertainty camera-0.cameramodel --cbmax 0.5 --unset key`
Step9: See if that output makes sense
Step9.1: `mrcal-show-residuals --magnitudes --set 'cbrange [0:1.5]' ./camera-0.cameramodel`
Step9.2: `mrcal-show-residuals --directions --unset key ./camera-0.cameramodel`
Step10: Convert the mrcal .cameramodel file to a photonvision json and import it: With GPTCALIBUTILS
