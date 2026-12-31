# Seeing meshes in 3D: parallax view, stereo and VR

`mesh_viewer` has three ways to look at a scene as if it stood in front of you. All are off until you switch them on.

| | Parallax view | Stereo | VR |
|---|---|---|---|
| Key | `P` | `S` | `V` |
| What it does | the display becomes a window: move your head and look around the mesh | a picture for each eye: the mesh stands before and behind the display | the mesh stands in your room: walk around it, look inside, take it in your hands |
| For | one person | everybody with glasses | one person, the others watch the monitor |
| You need | a webcam | cheap glasses with colored lenses (red / cyan or green / magenta) | a VR headset, e.g. a Meta Quest |
| To install | nothing | nothing | the headset's software on the computer (below) |
| Works on | Linux, Windows | Linux, Windows | Linux, Windows |

They can be combined: [stereo with the other two](#together-with-vr-or-the-parallax-view).

Coloring, edges, time series, the exploded view and everything else stay as they are set in the 3D view.

- [Getting the viewer](#getting-the-viewer)
- [Parallax view](#parallax-view): [start](#start), [set it up](#set-it-up-for-your-display), [settings](#settings),
  [several displays](#several-displays), [problems](#problems-with-the-parallax-view)
- [Stereo](#stereo): [start](#start-stereo), [settings](#stereo-settings), [calibrate it](#calibrate-it),
  [on a TV](#on-a-tv-or-a-projector),
  [with VR or the parallax view](#together-with-vr-or-the-parallax-view), [problems](#problems-with-stereo)
- [VR](#vr): [install on Linux](#install-on-linux), [install on Windows](#install-on-windows),
  [start](#start-vr), [controllers](#controllers), [menu](#the-menu), [monitor](#on-the-monitor),
  [slow computers](#on-a-slow-computer), [problems](#problems-with-vr)
- [Settings files and command line](#settings-files-and-command-line)

**VR tried so far**, with a Quest 2:

| | Linux | Windows |
|---|---|---|
| Desktop with an AMD graphics card | works well (WiVRn) | works well |
| Laptop with only the graphics of its AMD processor | works well (WiVRn) | too slow with Meta Horizon Link, usable with SteamVR and Steam Link |

On such a laptop, Linux is the better choice. With Steam Link, the button `☰` opens Steam's own menu instead of the
[viewer's](#the-menu); the *VR* panel on the monitor has the settings as well.

## Getting the viewer

- **Ready to start:** the newest [release](https://github.com/FelixKimmerle/mesh_tools/releases) has
  `mesh_viewer-windows-x64.zip` and `mesh_viewer-linux-x86_64.tar.gz`. Unpack it and start `mesh_viewer`. If Windows
  warns about an unknown app, choose *More info > Run anyway*: the program is not signed.
- **Build it** as described in the [main README](../README.md#building). Nothing extra is needed for any of them.
  `./nobcpp --no-vr` leaves VR out.
- **Test builds** of a branch, newer than the release: on GitHub under *Actions > Preview*, open the newest run and
  scroll down to *Artifacts*: `viewer-windows` or `viewer-linux` (needs a GitHub login).

The graphics card needs a Vulkan driver. On Windows it comes with the normal driver of the card. On Linux it is
usually there already, else install `vulkan-radeon`, `vulkan-intel` or `nvidia-utils` (Arch), or
`mesa-vulkan-drivers` (Ubuntu, Fedora; AMD and Intel).

---

## Parallax view

![The same scene with the head on the left, in the middle and on the right](images/parallax_view.png)

*The same scene with the head on the left, in the middle and on the right.*

The camera at the display finds your eyes, and the scene is drawn for where they are. The pictures of the camera are
not saved and do not leave the program, and the camera is only open while the parallax view is on.

### Start

1. Open a mesh and press `P` (or *Parallax* at the top left of the 3D view). The *Parallax* panel opens.
2. Look at the camera picture in the 3D view: your face should be marked in it. A hint tells you to aim the camera
   higher or lower if you are close to its edge. The mouse wheel over the picture changes its size.
3. Press `Shift+P` for a grid box behind the glass. It makes the depth easier to see.
4. Move your head slowly to the sides, up and down, and closer.

Rotating, zooming and everything else work as usual. `P` again switches it off.

### Set it up for your display

The viewer knows the size of most displays. It assumes that the camera sits in the middle of the upper edge, looks
straight ahead and sees 62° wide. To check this, set *Motion* to 1, switch the box on and move your head: the front
edge of the box stays at the edges of the view, and its walls should seem to stand still in the room. If they
do not:

1. Hold your head right in front of the camera, your eyes level with it, and click *My eyes are level with the
   camera*. This finds its direction.
2. Measure from the camera to your eyes, enter the distance and click *is my distance to the camera*. This finds how
   wide it sees (laptop cameras are often wider than 62°).
3. Sit as you usually do and click *This is my resting position*. From here the scene is as large as in the normal
   view.

This is saved for each computer.

**Placing the camera.** Your face has to stay in the picture, also when you come closer. A camera on a monitor at
chest height should look up by about 15°; on a laptop, open the lid a bit further. Light from the front helps. In
the dark many cameras deliver only half as many pictures, and the view follows less smoothly.

**Fullscreen on Wayland.** On Wayland (most Linux desktops today) a program cannot find out where its window is.
Press `F11`: in fullscreen the view is exact. `Ctrl+H` hides the panels. On Windows and X11 a window is exact too.

### Settings

Hover over a setting in the *Parallax* panel for what it does. The important ones:

| Setting | What it does |
|---|---|
| *Motion* | how much the view turns when you move. 1 is a real window, more exaggerates |
| *Depth* | stretches the scene in depth; 1 is undistorted |
| *Behind the glass* | 0: the front of the mesh sticks out of the display; 0.5 or more: all of it lies behind; less than 0: it comes out. `Shift` + mouse wheel in the 3D view changes it, too |
| *Follow* | whose eyes count when several people are in the picture: *First stays*, *Nearest*, *Who looks at it*, *Pinned* (click a face in the camera picture) or *Middle of all* |
| *Smoothing* | higher if the picture trembles, lower if it lags |
| *Look ahead* | makes up for the delay of camera and display. *Automatic* follows the images per second of the camera: in the dark it needs more light per image and is late. Move the slider yourself if the scene swims after you (higher), or trembles or overshoots when you stop (lower); your value then stays |

*Reset all of this* at the bottom brings the defaults back. The size of the scene is the zoom, as always.

A picture can only be right for one person at a time. The depth comes from the motion alone, because both eyes see the
same picture. With [stereo](#together-with-vr-or-the-parallax-view) as well, each eye gets its own.

### Several displays

*Displays > Add a display* fills another display with the scene as well. Enter where its middle is (in mm from the
middle of the main display: right, up, towards you) and how far it is turned. *Left of 1* and *Right of 1* fill this
in for a display of the same size beside the main one. It shows

- *The mesh itself*: in the middle of that display, from your angle to it, or
- *The scene continued*: all displays are windows into one scene. Zoom in until the mesh reaches the other display.

All displays use the same camera, so your face has to stay in its picture, turned away from it by less than about
60°. A second person can have a display of their own: switch *Same viewer as display 1* off there.

### Problems with the parallax view

The *Parallax* panel says what is wrong and tries again by itself.

| Message or problem | What to do |
|---|---|
| *no camera found* | plug the camera in; choose it under *Camera > Device* |
| *... is used by another program* | close the browser tab, video call or other program that uses it |
| *the system does not allow this program to use the camera* | Windows: *Settings > Privacy & security > Camera*, switch on camera access and *Let desktop apps access your camera* |
| *no permission to use /dev/video...* | Linux: `sudo usermod -aG video $USER`, then log out and in again |
| *not enough USB bandwidth* | choose a smaller *Picture* under *Camera*, or another USB port |
| *Few images per second* | more light; on Linux also try *Hold the frame rate in the dark* |
| the picture trembles | more light on your face, *Look ahead* on *Automatic*, more *Smoothing* |
| the depth looks wrong | [set it up](#set-it-up-for-your-display); on Wayland press `F11` |

---

## Stereo

![A heart for red / cyan glasses, Mount Everest for green / magenta ones](images/stereo.png)

*A heart for red / cyan glasses, Mount Everest for green / magenta ones.*

The two pictures for the eyes are shown in one, in two colors, and each lens lets only one of them through
("anaglyph"). This works on every display and projector, and in screenshots, for as many people as have glasses. They
all need the same kind.

### Start stereo

1. Put the glasses on: **red or green in front of the left eye**.
2. Open a mesh and press `S` (or *Stereo* at the top left of the 3D view).
3. If your glasses are not red / cyan, choose them in the panel *3D / VR > Stereo panel*. Do near things seem far away?
   Then the lenses are the other way round: `Shift+S`.

Give your eyes some seconds. It is easiest from a bit further back, straight in front of the display, in a room that is
not too bright.

For guests: `F11` fills the display, `Ctrl+H` hides the panels.

### Stereo settings

| Setting | What it does |
|---|---|
| *Lenses* | *Red / cyan*, *Green / magenta*, or *Other colors* of your own |
| *Method* | *Best match*: colors as close as possible. *Plain*: the strongest colors, but red or blue things can flicker. *Half color*: calmer. *Gray*: no colors, best for depth |
| *Color strength* | lower if colors flicker |
| *In front* | where the mesh stands. 0 %: just behind the display, 30 % (normal): in it, 100 %: just in front of it; more or less goes further. With the parallax view it is *Behind the glass*, the same setting as in the *Parallax* panel |
| *Limit the depth* | keeps the depth easy to look at, however close you zoom. Off: as deep as a real thing of this size, which is soon too much |
| *Most depth* | the limit: how far the two pictures may be apart, 2.5 % of the view's width normally. Higher is deeper and comes further out, lower is easier to look at |
| *Eye distance* | of those who watch: 63 mm is usual, 50 to 60 for children |
| *Distance* | from this display to those who watch, saved for each display. The cm values and *As seen from my place* use it; nothing else changes. At first: the resting position of the parallax view, 65 cm if you have not set one. While the parallax view is on and its camera sees you, the measured distance stands here and counts instead |
| *Field of view* | the perspective. Large: near things look much larger than far ones, as from very close. Small: calmer, as from further away. The mesh stays as large as it is. *As seen from my place* takes the angle that the view fills from this distance |

**Size and depth are separate.** The mouse wheel makes the mesh larger or smaller. `Shift` + mouse wheel moves it out of
the display, towards you, or into it, and it stays as large as it is. The view tells for a moment where the nearest and
the farthest thing are then, in cm from the display; the *Stereo* panel always does. This works in the parallax view,
too, with or without stereo.

**To get something close to you:** move it out with `Shift` + mouse wheel, then raise *Most depth* as far as it is
comfortable. If the left or right edge of the view cuts off something that stands in front of the display, that
disturbs: zoom out a bit, or move it back.

**As real as possible:** set *Distance* to how far away you sit, click *As seen from my place* and switch *Limit the
depth* off. The mesh is then as deep as a real thing of its size before you. If you zoom in, switch the limit on again.

**What looks best:** light or gray surfaces, or a color map that also changes its brightness. An eye that sees only red
or only cyan cannot see all colors as they are. The color bar is shown in the colors that the mesh has through the
glasses.

### Calibrate it

Every display and every pair of glasses is a bit different, and what one lens lets through of the other picture is seen
as a faint double: a *ghost*. The defaults are for usual displays. To do better, go through the steps under
*Calibration* in the *Stereo* panel. Each shows a picture to look at and what to look for; a second click brings the
scene back.

1. **Which eye is which:** a circle for the left eye, a square for the right one.
2. **Shades of gray**, without glasses: *Gamma*, until circles and lines are equally bright. Do this first, because the
   next two build on it.
3. **Ghosts for the left eye:** close the right one, and move *Remove, left* until the squares are gone.
4. **Ghosts for the right eye:** the same the other way round.
5. **Brightness for each eye:** with both eyes open, *Balance* until both squares are equally bright.
6. **How much depth is comfortable:** *Most depth*, until no ring is double.

Then look at a real scene. If there are still ghosts on a dark background, raise *Brighter black*, or choose a gray
*Background* in the *Settings* panel: nothing can be taken away from black.

This is saved for each display and each kind of glasses. For a second display or a projector, move the window there and
go through it again. A projector does not know how large its picture is: switch *Size as the display says* off and enter
the width. Switch off what changes colors by itself on the display (night light, dynamic contrast, HDR) before you
start.

### On a TV or a projector

1. Move the window there and fill the display: `F11`, `Ctrl+H`. Switch the parallax view off, it is for one person.
2. **The TV itself:** picture mode *PC* or *Game*; motion smoothing, sharpening and dynamic contrast off. If the HDMI
   input can be set to *PC* or *4:4:4*, do that: many TVs blur the colors otherwise, and each eye sees only some of them.
3. [Calibrate it](#calibrate-it), from where people will sit. Many TVs need a *Gamma* of about 2.4. Check the size of the
   picture there: 1107 mm wide for 50 inches, 1218 mm for 55, 1439 mm for 65.
4. Set *Distance* to where people sit.
5. Start with *In front* at 30 % and move the mesh out slowly with `Shift` + mouse wheel. The same settings give much
   more depth than on a computer: from 4 m, on 50 inches, 100 % is more than a meter in front of the TV.

A *Field of view* of 20 to 30° looks natural from far away. *As seen from my place* gives the true angle, less than 10°
for a TV across the room: right, but with little perspective.

### Together with VR or the parallax view

**With VR**, everybody else watches the monitor in depth. Press `S` as well, or switch it on in the
[menu](#the-menu) (page *Picture*). `Shift+V` still chooses [what they see](#on-the-monitor): in *Both eyes* it is the
very picture that the person in the headset sees with each eye, put into one; *Right eye* and *Spectator* get a second eye
of their own. *Spectator* is the calmest to watch.

**With the parallax view**, the scene also turns with your head, as real things do. That is the most realistic picture a
normal display can give, but for one person only: for everybody else it moves and is distorted. So for a group, switch the
parallax view off (`P`). The camera has to find your eyes behind the colored lenses; if it often loses you, more light
on your face helps. All displays of the parallax view are in stereo then.

### Problems with stereo

| Problem | What to do |
|---|---|
| near and far are swapped | `Shift+S` |
| things are double | *Limit the depth* on, lower *Most depth*; sit further away |
| faint doubles beside bright things | [calibrate it](#calibrate-it), steps 2 to 4; lower *Most depth*; gray background |
| colors flicker or seem to shine | lower *Color strength*, or another *Method* |
| no depth at all | are the right *Lenses* chosen? Some people cannot see depth from two pictures |
| it is hard to look at | *In front* 0 %, lower *Most depth* |
| things do not come closer | `Shift` + mouse wheel, higher *Most depth* |

Labels, the axes and the buttons lie flat on the display, not in the scene.

---

## VR

VR works through **OpenXR**, the common interface of VR headsets. The headset's software on the computer provides
it (the "OpenXR runtime"). Only one runtime can be active at a time, and it has to be the one your headset is
connected to.

| | Meta Quest and other standalone headsets | Headsets on a cable (Index, Vive, ...) |
|---|---|---|
| **Linux** | [WiVRn](https://github.com/WiVRn/WiVRn) | SteamVR or Monado |
| **Windows** | Meta Horizon Link, or SteamVR with the Steam Link app | SteamVR |

You also need some free space. Set up the boundary of the headset first, 2 x 2 m or more is nice for walking around.

### Install on Linux

For a Quest, with [WiVRn](https://github.com/WiVRn/WiVRn). It has two parts: a program on the computer and an app on
the headset.

**1. On the computer**

| Distribution | Command |
|---|---|
| Arch, EndeavourOS | `yay -S wivrn-server wivrn-dashboard` |
| Fedora | `sudo dnf install wivrn` (video encoding also needs the codecs from RPM Fusion) |
| Ubuntu | `sudo add-apt-repository ppa:lvra/wivrn`, `sudo apt update`, `sudo apt install wivrn-dashboard` |
| others | `flatpak install flathub io.github.wivrn.wivrn` |

Take the package of your distribution if there is one.

*Arch, EndeavourOS:* if the installation stops with missing `lib32-...` packages, install them first. They are needed
to build a part of WiVRn for old games, and come from the package source `multilib`, which is off by default:

```sh
sudo sed -i '/^#\[multilib\]$/,/^#Include/s/^#//' /etc/pacman.conf    # switches multilib on
sudo pacman -Syu
sudo pacman -S --needed lib32-gcc-libs lib32-glibc lib32-libglvnd lib32-vulkan-icd-loader
yay -S wivrn-server wivrn-dashboard
```

**2. So that the headset finds the computer**

```sh
sudo systemctl enable --now avahi-daemon
```

If a firewall is running, open UDP port 5353 and TCP and UDP port 9757:

```sh
# ufw (Ubuntu)
sudo ufw allow 5353/udp && sudo ufw allow 9757
# firewalld (Fedora, EndeavourOS); "not running" means that there is nothing to open
sudo firewall-cmd --permanent --add-service=mdns
sudo firewall-cmd --permanent --add-port=9757/tcp --add-port=9757/udp
sudo firewall-cmd --reload
```

**3. On the headset**

Start *WiVRn server* on the computer (`wivrn-dashboard`). Its wizard leads you to the app in the
[Meta Store](https://www.meta.com/experiences/7959676140827574/). The app and the program on the computer have to be
the same version. If one of them is newer, update the other one.

**4. Connect**

- **Wi-Fi:** put the computer on a network cable and the headset on 5 or 6 GHz Wi-Fi, both in the same network. Start
  the WiVRn app on the headset, choose your computer and follow the pairing steps.
- **USB cable:** steadier, and it charges the headset. Use a USB 3 cable and port. Install `adb` (`android-tools`, on
  Ubuntu `adb`), switch on [developer mode][devmode] for the headset, plug it in and allow USB debugging in the
  headset. Then click *Connect via USB* in the dashboard. If the picture stutters, switch the headset's Wi-Fi off.

WiVRn makes itself the active OpenXR runtime while the headset is connected. There is nothing else to set. Its
warning *No OpenVR compatibility detected* does not matter here: that is for Steam games.

**Headsets on a cable:** install SteamVR from Steam and make it the active runtime in its settings (*OpenXR*), or use
[Monado](https://monado.freedesktop.org/).

### Install on Windows

**Meta Quest with Meta Horizon Link**

1. Check that your computer meets [Meta's requirements](https://www.meta.com/help/quest/140991407990979/): Windows 10
   or 11 and a graphics card from their list. **Laptops:** look for your exact graphics chip there. Intel Arc is not
   supported, and do not count on graphics that are part of the processor.
2. Install the [Meta Horizon Link app](https://www.oculus.com/download_app/?id=1582076955407037) and sign in with the
   Meta account of the headset.
3. In the app under *Settings > General*:
   - *OpenXR Runtime*: click *Set Meta Horizon Link as active*. It is grey when it is already active.
   - *Unknown Sources*: switch it on. Otherwise only programs from Meta's store may use the headset.
4. Connect the headset with a USB-C cable (USB 3), or over Wi-Fi with Air Link.
5. In the headset, switch on *Quest Link* under *Settings > System*, then choose *Launch Quest Link*. You should now
   see the home screen of Link.

**Meta Quest with SteamVR**, e.g. if Meta does not support your graphics card

1. Install [Steam](https://store.steampowered.com/about/) and SteamVR on the computer, and the
   [Steam Link](https://www.meta.com/experiences/steam-link/5841245619310585/) app on the headset.
2. Start SteamVR. In its settings under *OpenXR*, click *Set SteamVR as OpenXR Runtime*.
3. Start Steam Link on the headset and connect it to the computer: computer on a network cable, headset on 5 or 6 GHz
   Wi-Fi.

**Other headsets:** SteamVR as above, without Steam Link.

If you use both, remember that the last one you made active counts. Switch back when you change the way you connect.

### Start VR

1. Connect the headset as above, so that you see the home screen of WiVRn, Link or SteamVR.
2. Open a mesh in `mesh_viewer` and press `V` (or *VR* at the top left of the 3D view).
3. Put the headset on. The scene is in front of you, 70 cm wide.

The other order works as well: the viewer looks for the headset every two seconds. The *VR* panel says what is
missing.

### Controllers

Cards beside the controllers explain the buttons for the first 25 seconds. Press the left stick in to switch them off, and
on again whenever you need them. If the resolution is low, they get larger, so that you can still read them.

| Button | What it does |
|---|---|
| Grip | hold the whole scene, near or far. It moves and turns with your hand, also when you twist the wrist. Pull your hand back and it comes closer |
| Both grips | pull apart: larger, together: smaller; turn |
| Grip + a stick | up / down: larger / smaller around the hand; left / right: turn |
| Left stick | up / down: fly where this hand points, the further away that is, the faster; left / right: turn an object, or step aside when you stand in the scene |
| Left stick, pressed in | shortly: the hints beside the controllers, on or off |
| `Y` / `X` | up / down |
| Right stick | left / right: turn an object around itself, or yourself when you stand in the scene; up / down: larger / smaller around what you point at |
| Right stick, pressed in | shortly: the exploded view, and back |
| Right stick held in + left stick | turn the object in every direction |
| Trigger, short | select a mesh, again: its element. With ID labels the element at once |
| Trigger, held | take one mesh out. If it is far away, flick the wrist up and it flies to your hand. Let go near its place and it slips back |
| `A` | bring the scene in front of you again |
| `B` | put all meshes that you took out back in their places |
| `☰` (left) | the menu |

**Lost?** Press `A`.

**What a stick turns, and around what.** An orange line shows the axis. It goes through the middle of the object, also
if that lies far from the origin of its file, or if you took it out and put it down somewhere else. Meshes that lie
together turn as one. If the scene has several things that are far apart, the one your hand points at counts, else the
one you look at. Only if you stand *in* the scene, on a landscape or inside of something, you turn yourself, in steps.
To turn an object in every direction, hold the right stick pressed in and push the left one: left / right turns it as
always, up tips the top away from you, down towards you. That is around a horizontal axis across your view. You can let
go of the right stick while you go on pushing the left one. Do not press the left one in as well: with WiVRn, both sticks
pressed in open its own menu. With *Keep level* on, up / down does nothing, and in a scene
you stand in, the left stick flies as always. `A` makes everything upright again.

**The grid on the floor** is at the height of your real floor. It is always around you, but its lines do not walk with
you: they are every 50 cm in your room.

The ring around a hand shows what it can do: blue, something is in reach; orange, it waits for the flick; green, it
holds something.

If the right stick flies (*Fly with* in the menu), the sticks and buttons change sides: `B` / `A` are up / down, `X`
brings the scene in front of you, `Y` puts the meshes back, and what the sticks do when you press them in is swapped, too.

Other controllers: on an Index, press the stick for the menu, and `B` / `A` on the left are up / down. Vive and Windows
Mixed Reality controllers have too few buttons for up / down. There, pressing the touchpad brings the scene in front
of you; *Meshes back* is also in the menu. On all three, pressing the stick already does something else: the exploded view
and the hints are in the menu, and you tilt an object by twisting it with the grip.

Nothing you move in VR changes the data or the other views.

What you hold follows your hand without its trembling. *Smoothing* in the menu (page *Moving*) sets how much: higher is
calmer, lower follows more directly, 0 is off. Above 3, it takes larger and slower movements for trembling, too. The same
goes for the menu when you carry it.

With the button *every movement* beside it, all of them are smoothed: what you hold starts and stops softly like
something heavy, always a bit behind your hand, and glides on for a moment when you let go. At 1 it is a tenth of a
second behind, at 10 a whole one; 2 to 3 is a good start.

**Inside of something: _Go inside_.** This button in the menu puts you into the middle of the scene, or keeps you where
you are if you are inside already, and makes it so large that you have room around you. Close walls are what makes the
view shake there: at 5 cm, every tiny error of the headset's position moves the picture twenty times as far as at one
meter.

**Room: _push close walls away_.** This switch in the menu (page *Moving*, normally on) does the same by itself: when you
let go inside a mesh and the walls are less than a meter around you, the scene grows around your head until they are 1.5 m
away. The picture stays the same, because everything gets larger and moves away at once. You only notice that the walls
feel further away and that a step takes you less far through the mesh. Switch it off if you want to put your head close
to a wall.

**The light** stays where it is in the room. It does not turn with your head as it does with the camera on the monitor,
so a surface keeps its brightness while you look around. To see something from its bright side, turn the scene.

**Lines that flicker.** The lines of a mesh are about as thin as a pixel of the headset, so with every small movement of
your head they land on the pixels differently. *Calm lines* (page *Picture*) is against that:

- *over time* (normally): each picture is mixed into the ones before it, which follow the movement of your head. The
  calmest and sharpest of the three. It needs a bit of time, which you can save again with *Anti-aliasing*: 2x is enough
  with it, and off is fine as well on a slow computer. (Not with *Save outside: off* there: that makes it slow.) A mesh
  that you move with your hand is only calm again when it stands still, and with transparent surfaces the filter is used
  instead.
- *filter*: spreads each line a little. Hardly costs any time, but fine details get softer.
- *off*

*Sharpness* below it sets the balance: lower is calmer and softer, higher is crisper. If it still flickers:

- WiVRn's app in the headset has the page *Post-processing*. Try *Supersampling: Normal* there, which is made against
  flickering edges, and *Sharpening* if the picture is too soft. The headset does this itself, so it costs the computer
  nothing.
- Switch the edges off, or make the mesh larger, so that the lines are further apart.

**Maps and landscapes: _Keep level_.** Normally the scene turns freely in every direction. For something you want to
stand on, take it, lay it down roughly flat, and switch *Keep level* on in the menu. It is straightened and stays
upright. You then drag it by the ground you point at, and twisting the wrist turns it like a knob.

### The menu

The menu hangs in the room to your left. Point at it: the trigger clicks, the stick scrolls, the grip carries it
elsewhere. It is always drawn with all pixels, however low the resolution of the rest is.

- **Scene:** in front of you, *Go inside*, *Meshes back*, life size (choose what one unit of the mesh is: mm, cm, m or km),
  *Keep level*, faces, edges, nodes, exploded view, opacity, ID labels.
- **Data:** what one mesh shows (if there are several, choose it at the top): its coloring, time steps and how fast they
  play, [complex fields and arrows](#fields-that-oscillate-and-arrows).
- **Open:** the meshes in a folder. The one you click takes the place of everything that is open, once it has been
  read; if it cannot be read, everything stays. *Add* shows it together with the others, *Remove* takes it away again.
  The list begins beside the mesh that is open, or in the folder you used the last time.
- **Moving:** smoothing, comfort, speed, which stick flies, start size, *push close walls away*, the grid on the floor,
  hints (what they do before you press the stick: *at first*, *always*, *never*).
- **Picture:** how long the last pictures took, pictures per second, resolution, *GPU budget*, anti-aliasing, *Calm
  lines* and *Sharpness*, *Save outside*, and what the monitor shows. More is in the *VR* panel on the monitor.
- **Controls:** the table above.

**Meshes from different files** often have nothing to do with each other, and their coordinates can lie far apart. A mesh
that you add in VR and that lies far away from the others is therefore shown to the right of them, in its true size
beside theirs. This is only so while VR is on: the data does not change, and on the monitor it is in its own place
afterwards. If it belongs to the others, it is where it belongs.

<a id="fields-that-oscillate-and-arrows"></a>**Fields that oscillate, and arrows** (page *Data*). If a mesh has complex
data, *amplitudes* shows it as it is, and *animated* plays one period of the oscillation again and again. *Arrows* shows
a field of vectors, also while it oscillates or its time steps play. You can set how long they are, how many, and
whether there are some inside of the mesh as well; for those, lower the *Opacity* below. Arrows go with their mesh when
you take it out. Meshes without vectors need a filter first, such as *Gradient* (on the monitor).

**Feeling dizzy?** While a stick or button moves you, the edge of the view fades to the floor of your real room.
*Comfort: much narrower* makes this stronger. Moving the scene with the grip and walking yourself are the calmest ways
to get around, which is also best for guests who try VR for the first time.

**ID labels** hang on the selected elements and on what you point at. If an element is too small to read them, a
magnified copy appears around it, like under a lens.

### On the monitor

`Shift+V` changes what everybody else sees on the monitor:

- *Right eye* / *Left eye*: what the person with the headset sees, without the small shaking of the head
- *Both eyes*: the pictures as they are sent to the headset, with figures (pictures per second, late ones, ...)
- *Spectator*: the person in the scene, seen from beside them; rotate and zoom with the mouse as usual
- *Off*: nothing, and the window hardly costs any time. Its menus work as usual

With `S`, those with colored glasses see it [in depth](#together-with-vr-or-the-parallax-view).

The view on the monitor is drawn in addition to the pictures for the headset, in its own time: with every second of
them, or every fourth when the graphics card is busy.

### On a slow computer

The viewer keeps the pictures on time by itself: with *Auto* beside *Resolution* (menu, page *Picture*; *Automatic
resolution* in the *VR* panel), it moves this slider between 60 and 150 %, so that the graphics card has as much to do as
*GPU budget* says. Move the slider yourself, and your value stays until you switch *Auto* on again.

100 % is what the headset's software asks for, and the headset never gets more than that: what is drawn above it only
makes the picture smoother. That helps with transparent surfaces and without *Calm lines: over time*, and hardly with
it. For more details in the middle, let WiVRn ask for more: *Render resolution* on the page *Video* of the settings of
its app in the headset (disconnect first). The headset then has more to do as well. If small colored blocks flicker in
the picture, it is too much for it.

**_GPU budget_** is how much of the time for a picture the viewer may use at most, 85 % normally. The headset's software
needs the same graphics card: WiVRn alone can take 40 % of a laptop's graphics chip. If there is not enough time for both,
the viewer uses less by itself, and tries more again later; how much it uses now is written below the settings. Higher is
sharper, but with less left for what comes unexpectedly: try it, and go back if there is red in the plot.

**What is too slow?** The plot on the page *Picture* (also in the *VR* panel) shows the last 10 seconds: how long the
processor (blue) and the graphics card (orange) worked for each picture of the headset, and in violet on top of both
what the view on the monitor took. The line is the time there was. Red marks the pictures that came too late. Below the
settings is what that means:

| The plot | The reason |
|---|---|
| red, and the colors reach the line | drawing takes too long: see the list below |
| the same, but only with the violet on top | the view on the monitor: number 6 below |
| red, but the colors stay well below the line | something else on this computer: mostly the headset's software, which corrects the lenses and encodes the video on the same graphics card. With WiVRn and an AMD or Intel chip, its share is written below |
| no red, but the view stutters, freezes or gets blocky | the pictures leave the viewer in time, so it is the encoding, the network or the headset. WiVRn shows these times itself, in the headset: press both sticks at once for its own menu, page *Statistics* |

If the picture gets too blurred, or there are still many late ones and the view stutters:

1. Fewer *Pictures/s* (menu, page *Picture*), for example 72 instead of 90: every picture then has a quarter more time.
   *Auto* leaves the choice to the headset. 40, 45 and 60 are half of what the headset shows: it then shows each picture
   twice, but still turns it with your head, so looking around stays smooth. Only what moves in the picture, and near
   things when you walk, move in larger steps. There is nothing in between, because the displays only know a few rates:
   for fine steps, use *GPU budget*. 60 needs a headset with 120 Hz, like a Quest 2, because at 60 Hz its displays
   flicker; its software then has to send 120 pictures, so on a laptop 72 or 45 may be the better choice. WiVRn can do
   this better by itself: in its app in the headset, on the page *Video* of the settings, set *Refresh rate* to 120 and
   switch *Application SpaceWarp* on. The displays still show 120, but only 60 are drawn, sent and unpacked, and each
   of them gets twice as much of the bit rate. Leave *Pictures/s* here at *Auto* or 60 then.
   If the headset's software does not let the viewer choose, only its own rate and half of it are offered.
2. *Save outside* higher (menu, page *Picture*). Around the middle, the lenses blur the picture and WiVRn sends fewer
   pixels of it. Up to 50 %, the default, that part only has no anti-aliasing, and in the headset you should hardly see a
   difference: it halves the work. Above, it also gets fewer pixels and more of the view belongs to it, which can be seen
   at the sides when you turn only your eyes. *Off* draws everything like the middle, for a fast computer.
3. *Anti-aliasing* off instead of 2x (menu, page *Picture*). With *Calm lines: over time* there is hardly a difference,
   except for the hands and for what you hold. Or a *Resolution* below 60 %: 100 % is what the headset's software asks
   for, which is more than its displays have, because the lenses stretch the middle of the picture.
4. No exploded view of large volume meshes: it draws all faces of every cell, and fewer pixels do not help. With
   millions of cells it is too much for a laptop without a graphics card.
5. *Opacity* at 1 for large meshes. Of transparent surfaces every layer is drawn, not only the nearest one. Small
   meshes do not mind, but one with hundreds of thousands of triangles takes about half as long again, most of all when
   you are inside of it. Edges off help as well.
6. *Monitor: off* if nobody watches (`Shift+V`; menu, page *Picture*), or *Every n-th picture* higher (*VR* panel, *On the
   monitor*). Close other programs that draw a lot.
7. A laptop has to be plugged in, and not in its power saving mode.

If the picture is too coarse at the sides, that is mostly WiVRn: it sends every pixel only up to about 14° around the
middle (a bit below straight ahead), every second one in each direction up to 26°, and down to every sixth outside. In
its app in the headset, *Streaming > Foveated encoding* sets how much it leaves out: 50 % normally, and at 30 % every
pixel arrives up to about 25°. (Disconnect first to change it.) The video then has twice as many pixels, so it needs a
higher bit rate, and the computer longer to encode it: on a laptop, go down in small steps.

If the picture is blocky, freezes or lags behind, but no picture is late, it is the connection:

- A USB cable is best ([how to with WiVRn](https://github.com/WiVRn/WiVRn#readme), "wired connection"); switch the
  headset's Wi-Fi off then.
- Without a cable: 5 GHz Wi-Fi, close to the access point, and the computer on a network cable. If the computer is on
  the same Wi-Fi as well, every picture goes through the air twice. A laptop can open a
  [hotspot of its own](#a-hotspot-for-the-headset) for the headset instead, which also works where there is no network.
- Lower the bit rate in the software of the headset. If the picture is only blocky while you move, and nothing freezes,
  try the opposite: a higher one, or fewer pictures per second, which leave more for each of them.

### A hotspot for the headset

A laptop on Linux can be the access point itself. With GNOME: *Settings > Wi-Fi > Turn On Wi-Fi Hotspot*. The laptop
then leaves the Wi-Fi it was in, so it has internet only through a cable.

1. With firewalld, the hotspot has a zone of its own (`nm-shared`), which rejects the headset (*connection refused*)
   even if the ports are open otherwise. Open them there as well, once:

   ```sh
   sudo firewall-cmd --permanent --zone=nm-shared --add-port=9757/tcp --add-port=9757/udp
   sudo firewall-cmd --permanent --zone=nm-shared --add-service=mdns
   sudo firewall-cmd --reload
   ```

2. Set it to 5 GHz, once: 2.4 GHz is too slow and too crowded for the pictures. `Hotspot` is the name that GNOME gives
   it.

   ```sh
   nmcli connection modify Hotspot 802-11-wireless.band a 802-11-wireless.channel 36
   ```

   Opening a 5 GHz hotspot is only allowed if the computer knows which country it is in, and many know it only from the
   Wi-Fi they are connected to, which they leave for the hotspot. It then fails with *802.1X supplicant took too long to
   authenticate*. Set the country (here Germany):

   ```sh
   sudo iw reg set DE   # until the next restart
   # Arch, for good: remove the # before WIRELESS_REGDOM="DE"
   sudo nano /etc/conf.d/wireless-regdom
   ```

3. Turn the hotspot on, connect the headset to it, then start WiVRn on the computer.

### Problems with VR

The *VR* panel shows these messages.

| Message or problem | What to do |
|---|---|
| *No OpenXR runtime is active on this computer* | Linux: WiVRn is not running, or the headset is not connected yet. Windows: make Link or SteamVR the active runtime, see above |
| *The OpenXR runtime does not answer* | start WiVRn, Link or SteamVR; restart it if it is running |
| *... is there, but sees no headset* | the headset is off, asleep or not connected; on Windows perhaps the wrong runtime is active |
| *The headset is connected to ..., but the viewer runs on ...* | the computer has two graphics chips, as many laptops do. Start the viewer with the option that the message gives, e.g. `mesh_viewer --device "NVIDIA"` |
| *This mesh_viewer was built without VR* | build it without `--no-vr` |
| *VR was switched off after 3 errors* | the reason is behind it. Restart the headset's software and press `V` again |
| Linux: the headset does not list the computer | is `avahi-daemon` running, are both in the same network, is the firewall open? |
| Linux: it is listed but does not connect | is port 9757 open (TCP and UDP), are both parts of WiVRn the same version? *Connection refused* with a hotspot: [open the port there too](#a-hotspot-for-the-headset) |
| Windows: the headset stays in its waiting room | switch *Unknown Sources* on in the Link app |
| the scene is gone | press `A` |
| the floor is too high or too low | set the floor again in the headset |

More details are in the *Log* panel of the viewer.

---

## Settings files and command line

The settings are saved for each computer when the viewer closes: `parallax.ini`, `stereo.ini` and `headset.ini` in
`~/.local/share/mesh_viewer/` (Linux) or `%APPDATA%\mesh_viewer\` (Windows). Delete a file to start from the defaults.

| Option | |
|---|---|
| `--parallax` | start with the parallax view |
| `--camera <source>` | with this camera, or a recording (`.mjpeg` or a directory of images) |
| `--eye <x>,<y>,<z>` | without a camera, for a fixed position of the eyes: mm from the middle of the display, right, up, towards you |
| `--stereo [glasses]` | start in stereo, for `red-cyan` or `green-magenta` glasses; without them: for those chosen last, red / cyan at first |
| `--vr` | start with VR |
| `--vr-monitor <view>` | the same, with `right`, `left`, `both`, `scene` (spectator) or `off` on the monitor |
| `--fullscreen` | start in fullscreen |
| `--device <name>` | use this graphics card; `--list-devices` lists them |

**Scenes to try** are in `res/`: Mount Everest, the center of Stuttgart, eddy currents above a coil, and a heart.

```sh
mesh_viewer res/stuttgart.vtu --color height --view -z --parallax
mesh_viewer res/everest.vtu --color height --vr
mesh_viewer res/everest.vtu --stereo red-cyan
mesh_viewer res/heart_wave.exo --color wave --vr
```

`python examples/parallax_scenes.py` makes the first three from open map data and our own simulation (in `tmp/scenes`).
It needs `numpy` and `Pillow`; change it for another mountain or city.

How all of this is built is described in the [README of mesh_viewer](../mesh_viewer/README.md#source-layout).

[devmode]: https://developers.meta.com/horizon/documentation/android-apps/enable-developer-mode
