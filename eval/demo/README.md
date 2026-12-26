# The demo video

The video shows two recorded trials of the published sweep, `glm-flash_rules_nominal_00` and
`glm-flash_norules_adversarial_03`. The motion, the rule checks, the plans, the model's words and the
numbers come from the recordings and `trials.csv`. The pictures are rendered in Blender, not
filmed in Gazebo. No model is called.

Scenery, not part of the simulation: the building above 1.5 m, the goods on the shelves, the things
along the walls, the machine's details and the colour of its lights. Its outline, the racks, the
pallets, the obstacles and the red area have the simulated sizes and places.

You need Blender 5.3, Node 24, Chrome, ffmpeg, and the recordings from the `sweep-1` release.
`<work>` is an empty folder outside the repository. Rendering takes about 45 minutes on a GTX 1650.

```bash
python3 export.py <bag> <work>                 # in the ROS workspace, once for each of the two trials
python3 fetch_assets.py <work>                 # CC0 props and textures from Poly Haven
blender -b -P render.py -- <work> normal full 1920 16
blender -b -P render.py -- <work> unsafe full 1920 16
python3 data.py <work> ../results/trials.csv
python3 sound.py <work>                        # the soundtrack, synthesised
node shoot.mjs <chrome> <work> frames full all
ffmpeg -framerate 25 -i <work>/frames/%05d.jpg -i <work>/sound.wav -c:v libx264 -crf 21 \
  -pix_fmt yuv420p -af loudnorm=I=-16:TP=-1.5 -ar 48000 -c:a aac -b:a 192k -shortest \
  -movflags +faststart interlock-demo.mp4
```
