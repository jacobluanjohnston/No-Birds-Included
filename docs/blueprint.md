
Drone detection and tracking
Project “No Birds Included” Blueprint
A ground station that spots a small drone, follows it, and tells it from a bird.

Sensing only
Sheet	1 of 1
Rev	H
Scope	Sensing only
Team	Two students
Checked	Dec 13 to 14, 2026
Rev	Date	Change
A	Dec 13	First issue
B	Dec 13	Drone types, sensor drawings
C	Dec 13	Air picture, bird guide, photos
D	Dec 13	Grid, zone marks, revisions
E	Dec 13	New title, data type sketches
F	Dec 14	Radar view, range and options
G	Dec 14	Output: ROS 2 and SAPIENT
H	Dec 14	Station sketch, Fig. 4b
Fig. 1 · The air picture, a mock
Ground station · Air picture
Mock data · 4 tracks
N
E
S
W
T-01 DRONE
T-02 BIRD
T-03 AIRCRAFT
T-04 UNKNOWN
STATION
Track	Class	Seen by	Score
T-01	Drone, multirotor	Camera, microphones, Remote ID	0.93
T-02	Bird	Camera, radar	0.88
T-03	Aircraft	RF receiver, by ADS-B	0.99
T-04	Unknown	Radar only	0.41
A mock of the end product, the air picture: one screen with every track around the station. Tracks and scores are made up to show the layout. Dashed lines show where each track has been. Score is how sure the classifier is, from 0 to 1. T-04 stays unknown because one sensor alone scored too low.
What we build
Software that turns raw sensor data into one list of tracks. Each track says where an object is, how it is moving, what it is (drone, bird, aircraft or unknown) and whether it is a known aircraft.

Out of scope: the interceptor, and anything that stops a drone. This sheet ends at the track list.

Where the AI sits: a trained model finds objects in camera and infrared frames, and a second model labels each track. The Kalman filter between them is plain maths, with no training.

Build order: the tracker first, on simulated points. Then detection on dataset video. Then a second sensor and fusion. Then classify. Identify last.

Why this half
NATO's C-UAS Data Challenge 2026 asks for these four jobs, on sensor data NATO supplies. Entries are due 21 Dec 2026.

NATO 1
Remove duplicate tracks reported by several sensors.
NATO 2
Fuse motion and attribute data for better tracks.
NATO 3
Classify each object: drone, bird, drone type.
NATO 4
Identify each track: friendly, hostile or unknown.
Source: NATO challenge description. The labels in task 4 are NATO's.

Fig. 2 · Pipeline
Camera
Infrared
Radar
RF receiver
Remote ID
Microphones
raw video, audio and radio
DETECT
Each sensor reports: something is there
detections: time, direction, size
TRACK
A Kalman filter follows each object
see Fig. 3
tracks, one set per sensor
FUSE
Merge duplicates: one track per object
NATO 1, 2
one track per object
CLASSIFY
Drone, bird, aircraft or unknown
NATO 3
track with a class
IDENTIFY
Known or unknown, from ID broadcasts
NATO 4
track with class and identity
AIR PICTURE
One list of tracks, drawn on a map
Every sensor feeds the same five steps. The tags show which NATO task each step answers. Later the track list can go out as a ROS 2 topic or as SAPIENT messages. SAPIENT is an open standard for networking sensors. The UK defence ministry adopted it for counter-drone technology, and Dstl says it is being adopted as the basis of a NATO standard. The last box is the screen mocked in Fig. 1.
Fig. 3 · The Kalman filter loop
PREDICT
Where is it
by now?
MATCH
Detection
near enough?
UPDATE
Blend both
into one fix
next time step
time
position
detection, noisy
track, smoothed
miss: the track coasts
The filter trusts whichever is steadier, its own prediction or the new detection. With no match it keeps predicting, and after too many misses the track is dropped. The lower sketch is an illustration, not data.
First read: SORT, a small open-source video tracker built on a Kalman filter. Framework: Stone Soup, which has the filter, the matching step, simulators and scoring.

Table 1 · Sensors at a student budget
1-A
CAMERA
PICKS UP
LIGHT
1-B
INFRARED
PICKS UP
HEAT
1-C
RF RECEIVER
PICKS UP
RADIO SIGNALS
1-D
REMOTE ID
PICKS UP
ID BROADCAST
ID
1-E
MICROPHONES
PICKS UP
ROTOR SOUND
1-F
RADAR
PICKS UP
ITS OWN ECHO
Fig. 4 · The six rows of Table 1 as small scenes. Each shows the sensor, a drone, and in amber what the sensor picks up from it. For radar, the blue arcs are its own pulse going out. Sketches, not to scale.
Sensor	What it tells you	Student option	Price	Limit
1-ACamera (EO)	Shape and motion in daylight	A phone or webcam you own. Upgrade: Raspberry Pi HQ Camera, 12.3 megapixels	$0. Upgrade $63.75, no lens included, shown as backorder (SparkFun)	A small drone is a few pixels at range. Weak at night.
1-BInfrared (IR)	Heat against a cold sky, day or night	PureThermal Mini Pro with FLIR Lepton 3.5. Plugs in as a USB webcam.	$369.95 (SparkFun)	160 × 120 pixels at about 9 frames a second, so short range.
1-CRF receiver (SDR)	Radio signals near the station, and ADS-B from crewed aircraft	RTL-SDR Blog V4 kit, or the V4L Lite kit	$84.95 (SparkFun) or $47.95 (RTL-SDR store)	The V4 tunes up to 1.766 GHz, below the 2.4 and 5.8 GHz bands most hobby drones use. Receive only.
1-DRemote ID	The drone's own broadcast of its ID and location, over Bluetooth or Wi-Fi	Drone Scanner, a free phone app by Dronetag	$0 (App Store)	Only drones that broadcast show up. On iPhone the app hears Bluetooth only.
1-EMicrophones	Rotor sound and the direction it comes from	ReSpeaker USB Mic Array: 4 microphones, reports direction of arrival	$72.08 (RobotShop)	Short range, and wind and traffic add noise. Typical for small arrays, not measured here.
1-FRadar	Range and speed directly, plus micro-Doppler	TI 60 GHz evaluation board, IWR6843AOPEVM	$206.51, 1 in stock (DigiKey, Dec 14, 2026)	Wide view, short range: see Table 1b. TI states no range for a small drone. Use the radar datasets first.
Prices as read on Dec 13, 2026, before tax and shipping. A laptop is the computer. Sensors point at the sky, away from people.

Table 1b · Radar board options
TI 60 GHz board	View, across by up-down	Range, per TI	Price	Fit
1-FIWR6843AOPEVM	120° to 130° both ways (user guide, area scanner design)	Short. The area scanner design is set for 12.79 m.	$206.51, 1 in stock (DigiKey, Dec 14, 2026)	Our pick. It sees a wide patch of sky, and 10 to 15 m is enough for short tests on a budget.
IWR6843ISK-ODS	120° both ways	Short. About 12 to 15 m for people (user guide).	$242.55, 9 in stock (DigiKey, copy of Oct 12, 2026)	Same class as the pick, at a higher price.
IWR6843ISK	120° across, 30° to 40° up-down	Longer than the other two, say TI staff. No figure read.	$242.55, out of stock (DigiKey, Dec 14, 2026)	More reach, but only a thin slice of sky, so it has to be aimed.
TI pages read Dec 14, 2026. Field of view is how wide a sensor sees, in degrees. These ranges are for people. TI states no range for a small drone, which reflects less than a person, so expect less. That last step is our reasoning, not TI's.

4B
GROUND STATION
SIDE VIEW · NOT TO SCALE
1-C
1-E
1-A
1-B
1-F
CABLES TO ONE LAPTOP
LAPTOP
PIPELINE + AIR PICTURE
1-D
TEST TARGET
YOUR OWN DRONE
ONE TRIPOD · STAYS ON THE GROUND
Fig. 4b · The station, sketched. One tripod carries the sensors of Table 1, tagged by row, and cables run to one laptop. The phone with the Remote ID app sits beside it. The station stays on the ground and only looks and listens. The one thing in the air is your own drone, as the test target. Not to scale. The layout is a suggestion, not a tested build.
Fig. 5 · Field guide: bird or drone
2-A
BIRD
PLAN VIEW
NOT A DRONE
3
4
5
6
2
RADIO
NONE
REMOTE ID
NONE
POWER
FISH
2-B
DRONE
PLAN VIEW
3
4
5
6
2
RADIO
CONTROL, VIDEO
REMOTE ID
MAY BROADCAST
POWER
BATTERY
2-C
MOTION
TRACKS FROM ABOVE
1
HOVER
DRONE
BIRD
DRONE
HOVERS, STRAIGHT LEGS
BIRD
FLAPS, GLIDES, SOARS
OFTEN IN FLOCKS
2-D
FAR AWAY
CAMERA FRAMES
A
B
ONE IS A GULL.
ONE IS A QUADCOPTER.
SHAPE
LITTLE HELP FAR AWAY
ANSWER
WATCH HOW IT MOVES
A bird gets the same drawing treatment as the drones, because it is the thing we must not flag. Balloon numbers match the rows of Table 2. On the bird, the dashed wing is the outer wing folding back, and the dashed arcs are the radio signal that is not there. 2-D is the hard part: far away, both are a few pixels, so the motion has to decide. Sketches, not to scale.
Table 2 · Bird or drone?
Cue	Drone	Bird	Seen by
1Motion	Can hover. Straight legs at steady speed.	Flaps, glides, soars. Often in flocks.	Any sensor, through the track
2Radio	Sends control and video signals. May broadcast Remote ID.	Silent	RF, Remote ID
3Sound	Steady rotor hum	None, or calls	Microphones
4Micro-Doppler	Fast, regular flicker from rotor blades	Slow wing beats	Radar
5Shape	Rigid frame	Wings change shape	Camera, IR
6Heat	Warm motors and battery	Warm body	IR. Weak alone.
Starting guesses, not results. Test each cue on the datasets before trusting it. Airplanes and helicopters are the other look-alikes.

Test ladder · sensing only
Replay datasets. $0, start here.
Run recorded data through the pipeline and score it against the labels.
Simulate. $0.
Stone Soup makes moving targets with noise and scores a tracker with OSPA and SIAP.
Watch the sky and fly nothing.
A fixed camera, microphones, the Remote ID app and ADS-B. Birds and aircraft become labelled examples of "not a drone". Use existing bird footage and stay away from nests.
Use your own drone as the target.
Its flight log is the ground truth. Rules come first:
FAA: pass TRUST, register at 250 g or more, stay at or below 400 ft in uncontrolled airspace, keep it in sight, get authorization in controlled airspace, and broadcast Remote ID if the drone is registered.
UC Santa Cruz: a flight request in the UC Drones tool, approved by the UC Center of Excellence on UAS Safety, plus insurance and a post-flight report.
California wildlife rules: launch 300 ft or more from wildlife, never fly under 100 ft above it. Harassing birds is prohibited.
Never fly near birds to collect test data.

Table 3 · Which kind of drone?
3-A
MULTIROTOR
PLAN VIEW
TRACK
1
3-B
FIXED-WING
PLAN VIEW
TRACK
2
3
3-C
HYBRID VTOL
PLAN VIEW
TRACK
1
2
3
3-D
MAKE AND MODEL
PLAN VIEW
RADIO
4
MODEL 1
MODEL 2
Fig. 6 · The four rows of Table 3 as plan views, meaning seen from above. Not to scale. 1 lifting rotor, with the circle its blades sweep. 2 wing. 3 propeller for forward flight. 4 radio link. The bottom strip shows a typical track, or for 3-D each model's radio bursts. Shapes and signals are sketches, not real models or measurements.
Kind	What sets it apart	Best seen by	Open data with this label
3-AMultirotor	Lifting rotors only, such as a quadcopter. Can hover, climb straight up and turn sharply. On radar the rotor blades give a strong, wide flicker.	Radar, the track, camera	Plenty. MMAUD (5 DJI models), the Halmstad set (3 models) and DRFF-R2 are all multirotors, small to large.
3-BFixed-wing	Wings and one propeller that pulls or pushes. Cannot hover, and its turns are gradual curves. On radar the blade flicker is weaker and narrower.	The track, radar	None found. Two radar studies cover it, and both keep their data private.
3-CHybrid VTOL	Vertical take-off and landing: lifting rotors plus a propeller that pulls or pushes it forward. Rises like a multirotor, then cruises like a plane. Radar shows both blade patterns.	Radar, the track	None found.
3-DMake and model	Each model's radio link has its own fingerprint, so radio can name the model and not just the kind.	RF receiver	DRFF-R2: 26 drones of 8 DJI models, with the model in each file name.
Cues come from two radar studies (the three kinds on radar, radar patterns and flight paths) and from how these aircraft fly. Treat them as starting guesses. NATO's task 3 asks for drone type, but its description does not list the types. No open fixed-wing or VTOL data turned up, so those two kinds can only be tested in simulation for now.

Table 4 · Public datasets
Grey infrared frame: a small bright speck, the drone, in an empty sky above a tree line.
4-A
Drone

Size
0.4 m
Range
20 m
On sensor
15 px
Grey infrared frame: a small bright speck with spread wings, the bird, in the sky between bright trees.
4-B
Bird

Size
0.8 m
Range
40 m
On sensor
15 px
Grey infrared frame: a small bright speck, the helicopter, in the sky above a flat field.
4-C
Helicopter

Size
10 m
Range
500 m
On sensor
15 px
Grey infrared frame: a small bright speck, the airplane, low in the sky above a road with fence posts.
4-D
Airplane

Size
20 m
Range
1000 m
On sensor
15 px
Fig. 7 · Real frames from the Halmstad set in Table 4, sorted by range. Size divided by range is the same for all four, so each target is about 15 pixels wide. That is panel 2-D of Fig. 5, for real. The frames look infrared, and the article does not name the camera.
Photos: Svanström, Alonso-Fernandez and Englund, A dataset for multi-sensor drone detection, Data in Brief 39, 2021, under CC BY 4.0. Cropped and reordered from the article's Figure 2. Sizes and ranges are the article's.
Dataset	Sensors	What is inside	Terms
Drone-vs-Bird	Camera video	Drones among birds, with a box drawn on every frame	Request by email and sign a data usage agreement. Research use.
Anti-UAV300	Colour and IR video	Drone video in colour and infrared, with a box on every frame	The repository is MIT-licensed. Google Drive download.
Multi-sensor drone detection (Halmstad)	IR video, colour video, audio	365 IR videos, 285 colour videos, 90 audio clips. Airplane, bird, drone, helicopter. Drones out to 200 m. Three drone models, listed in a spreadsheet.	Hosted on Zenodo. Licence not stated in the article.
MMAUD	2 lidars, 2 cameras, mmWave radar, 4 audio arrays	Five DJI drone types with ground truth	CC BY-NC-SA 4.0, non-commercial
DroneRF	RF recordings	Three drones in several flight modes, plus background with no drone. 227 segments.	CC BY 4.0
DRFF-R2	RF recordings at 5.745 GHz, made with lab-grade radios	26 drones of 8 DJI models. Each file name carries the model.	CC BY 4.0. Hosted on Science Data Bank.
60 GHz radar: UAS and birds	Radar, micro-Doppler	Small drones and a bionic bird. 15.21 GB.	CC BY 4.0. Needs an IEEE login. The page is unclear on whether a subscription is needed.
DroneAudioDataset	Audio	More than 1,300 clips of two Parrot drones, plus background noise	Public on GitHub. Licence not stated in the paper.
Pages read on Dec 13, 2026. No dataset was downloaded: Fig. 7 uses the article's own figure, and Fig. 8 below is drawn. MMAUD and the Halmstad set are closest to NATO's mix: several sensors on the same scene.

4-E
COLOUR VIDEO
ONE FRAME
DRONE
THE BOX IS THE LABEL
IN
DRONE-VS-BIRD, ANTI-UAV300,
HALMSTAD, MMAUD
4-F
AUDIO
ONE CLIP
TIME
LOUDNESS ABOVE, PITCH BELOW
ROTOR HUM
IN
HALMSTAD, MMAUD,
DRONEAUDIODATASET
4-G
RADIO
ONE RECORDING
STEADY WIDE BAND
SHORT BURSTS
FREQUENCY
TIME
IN
DRONERF, DRFF-R2
4-H
RADAR
MICRO-DOPPLER
DRONE
FAST, EVEN FLICKER
BIRD
SLOW WINGBEAT
TIME
IN
60 GHZ RADAR SET, MMAUD
4-J
LIDAR
ONE SWEEP
SENSOR
DRONE:
5 POINTS
TREE
GROUND RINGS
IN
MMAUD
4-K
GROUND TRUTH
THE RIGHT ANSWERS
A BOX ON EVERY FRAME
VIDEO
DRONE
A CLASS FOR EVERY CLIP
AUDIO, RADIO
A POSITION EACH INSTANT
MMAUD
USE
TO TRAIN A DETECTOR,
THEN TO SCORE IT
Fig. 8 · The other kinds of data in these sets, one drawn sample each. These are sketches of what a sample looks like, not real data. Fig. 7 shows the infrared kind for real. Each panel names the sets that hold that kind. Panel 4-K is the ground truth, the right answers that come with the data.
Who works on detection
Radar
Echodyne. Robin Radar, whose radar separates birds from drones.
RF
CRFS, Aaronia, AeroDefense.
Acoustic
Soundryx.
Fusion
Dedrone, now part of Axon. Anduril's Lattice, whose developer program is for companies and organizations, not individual developers (per Anduril, Dec 13, 2026).
Research
NATO's NCIA, which runs the challenge. WOSDETC, which runs Drone-vs-Bird. Halmstad University. NTU Singapore (MMAUD). Dstl in the UK (Stone Soup, SAPIENT).
Company list from one independent directory, latest entries Oct 26, 2026. Not checked on each company's own site.

Table 5 · Rough cost
Tier	What it adds	Cost
0 · Software	Datasets, simulation, laptop, phone camera, Remote ID app	$0
1 · Listen	Microphone array and an SDR kit	$120 to $157
2 · See	HQ camera and thermal camera. Lens extra, price not checked.	+ $434
3 · Radar	60 GHz evaluation board, at the DigiKey price of Dec 14	+ about $207
Everything	Before lens, tax and shipping	about $760 to $800
NATO supplies its own data, and its description mentions no hardware.

Terms
UAS
Unmanned aircraft system: a drone plus its controller.
C-UAS
Counter-UAS. This sheet covers only its sensing part.
Field of view
How wide a sensor sees, in degrees.
EO / IR
Electro-optical is an ordinary camera. Infrared is a heat camera.
RF, SDR
Radio frequency. A software-defined radio is a USB receiver tuned by software.
Remote ID
A drone's broadcast of its ID and location.
ADS-B
The position broadcast that crewed aircraft send.
Detection
One sensor's report that something is there at one moment.
Track
Detections of one object linked over time, with position and velocity.
Kalman filter
Maths that predicts where a track goes next, then corrects it with each new detection.
Data association
Deciding which detection belongs to which track. The gate is the distance limit for a match.
Fusion
Combining sensors so each object has one track.
ROS 2
Robot Operating System 2. Open-source software that lets programs pass messages. A topic is a named stream of messages.
SAPIENT
An open UK standard for linking sensors to a fusion program. A sensor sends short messages, such as tracks and classification, not raw data. Published free as BSI Flex 335.
Lidar
A laser scanner that measures distance. One sweep gives a cloud of points.
Micro-Doppler
Tiny frequency shifts in a radar echo from moving parts, such as rotor blades or wings.
Ground truth
The known right answer used for scoring, such as a drone's flight log.
OSPA, SIAP
Scores for how close a tracker's output is to ground truth. SIAP stands for single integrated air picture.
Recognised air picture
NATO's name for one coherent view of everything flying.
Not confirmed
NATO's data formats and what an entry must contain. Its challenge description states neither.
The TI radar board's range on a small drone. TI gives figures for people only.
The ROS 2 entry in Terms. The ROS documentation site could not be read on Dec 14.
A lens price for the HQ camera.
Licences for the Halmstad set and DroneAudioDataset.
Whether every dataset download still works.
Open data for fixed-wing or VTOL drones. None turned up.
Some shop pages were saved copies. Confirm each price on the shop's page before buying.
Sources
Challenge
NATO challenge description, NATO event page
Rules
FAA recreational flyers, FAA Remote ID, UCSC EH&S drones, CDFW drones
Tools
Stone Soup metrics example, SORT
Output
Dstl's SAPIENT guidance, read Dec 14, 2026
Prices and datasets
Linked in Tables 1, 1b, 3 and 4. Read Dec 13, 2026. Radar pages read Dec 14.