# RESQ: complete project guide

**An autonomous rescue robot that explores an unknown building, finds survivors, follows their clues and comes home.**

SparkX, IIT Bombay Techfest 2026. UG category, Theme U1: *Autonomous Disaster Response and Rescue Robot in ROS and Gazebo*.

> **How to read this guide.** It describes the project as it should look when tonight's work is finished. Not everything
> is finished yet, so each feature carries a mark:
>
> | Mark | Meaning |
> |---|---|
> | ✅ | Built, and shown working in a full simulated mission |
> | 🧪 | Built and tested in parts, but the final version still needs a full mission |
> | 🔄 | Planned for tonight, not finished when this was written (16 December 2026, about 22:40) |
> | ⚪ | Not part of this version |
>
> **Before showing this to judges, update every 🧪 and 🔄.** If something did not get finished, move it to
> [Known limits](#16-known-limits). Never present a 🔄 item as done.

## Contents

1. [The project in one minute](#1-the-project-in-one-minute)
2. [What we are aiming for](#2-what-we-are-aiming-for)
3. [A mission from start to finish](#3-a-mission-from-start-to-finish)
4. [What we used](#4-what-we-used)
5. [The robot](#5-the-robot)
6. [The worlds](#6-the-worlds)
7. [How the software fits together](#7-how-the-software-fits-together)
8. [Each part in detail](#8-each-part-in-detail)
9. [The AI and machine learning](#9-the-ai-and-machine-learning)
10. [The decision maker](#10-the-decision-maker)
11. [Safety](#11-safety)
12. [The 3D viewer](#12-the-3d-viewer)
13. [How we test it](#13-how-we-test-it)
14. [Results so far](#14-results-so-far)
15. [What is being finished tonight](#15-what-is-being-finished-tonight)
16. [Known limits](#16-known-limits)
17. [How it matches the judging criteria](#17-how-it-matches-the-judging-criteria)
18. [How to run it](#18-how-to-run-it)
19. [Demo plan](#19-demo-plan)
20. [Questions judges may ask](#20-questions-judges-may-ask)
21. [Facts to remember](#21-facts-to-remember)
22. [Glossary](#22-glossary)
23. [Where everything is](#23-where-everything-is)

---

## 1. The project in one minute

After a disaster, rescuers may have no usable map of a building. Our robot, **RESQ**, is put at the entrance and works
alone:

1. It **explores** and draws its own map.
2. It **finds people** with a camera and remembers where they are.
3. It **drives to each person**, checks they are really there, and asks for the rescue to be confirmed.
4. A rescued person may give a **clue**, such as "another person is beside the red tank". The robot looks up the red tank
   in its memory, or keeps exploring until it finds one, and searches there.
5. It **returns to base** when nothing reachable is left to search, or when time is running out.

Everything happens in the **Gazebo simulator**. There is no physical robot.

**The main idea:** the robot does not just react to what it sees. It **remembers**, and it uses a new clue to look again
at places it already knows.

---

## 2. What we are aiming for

### The goal

A robot we can place in a building it has never seen, that finds every reachable survivor, reports only real people,
follows clues, and always comes home.

### What "finished" means for this version

| Goal | Target | State |
|---|---|---|
| Work without a map or human control | Every mission | ✅ |
| Find survivors without being told how many there are | Every mission | ✅ |
| Remember people, landmarks, routes and clues, and save them | Every mission | ✅ |
| Return to a known place because of a clue | Shown live | ✅ on our main map |
| No false rescues | 0 in our test missions | 🧪 0 in the 4 missions flown since the fix; its final version needs one full mission |
| Not get trapped in narrow gaps | Finishes by itself, not through the time limit | 🔄 |
| Keep a safe distance from people | Robot centre at least 0.60 m away wherever the route allows | 🔄 |
| Work in buildings it was not tuned for | Random buildings, reported honestly | ✅ 3 different ones so far |
| Show the judges what it is thinking | Live 3D view and replays | ✅ |

### What we deliberately do not claim

- A success rate. We have flown too few missions in random buildings for that.
- That it works on a real robot. Everything is simulated.
- That it works for every kind of person. It was tested with one standing figure.

---

## 3. A mission from start to finish

This is a real mission on our main map (`review_live_001`, 16 December), recorded by the robot itself.

| Time | What the robot did | Why |
|---|---|---|
| Start | Began at base with **no map** | The brief does not allow a supplied map |
| Within seconds | Saw and stored the **red tank** | Landmarks may matter later, even if no clue mentions them yet |
| about 30 s | Saw a person and drove to them | A possible survivor is more urgent than exploring |
| about 50 s | Stopped 0.99 m away; **rescue 1 confirmed** | Close, recent camera evidence, and within the 1.2 m limit |
| Same moment | Received the clue *"a survivor is beside the red tank"* | Clues are released only after a confirmed rescue |
| Same moment | **Found the red tank in memory** and drove back to it | It had stored the tank before the clue existed |
| about 100 s | Searched around the tank, then entered the room behind it | The map showed parts of the clue area it had not seen |
| about 185 s | **Rescue 2 confirmed** | |
| Until about 10 min | Checked the rest of the building | It does not know how many people there are |
| 655 s | **Back at base**, files saved | Nothing reachable was left to search; the camera had seen 99% |

**One honest detail:** the clue led the robot into the right room, but it ended the clue search 5 seconds before it
recognised the person. So the mission rescued everyone, but recorded the clue as "unresolved". See
[Known limits](#16-known-limits).

---

## 4. What we used

### Main tools

| Tool | What it is | What we use it for | Why we chose it |
|---|---|---|---|
| **ROS 2 Jazzy** | The standard framework for robot software | Connects all our programs | The brief asks for ROS; this version has long-term support |
| **Gazebo Harmonic** | A physics and sensor simulator | The building, the robot, its laser and camera | The matching version for ROS 2 Jazzy |
| **SLAM Toolbox** | A mapping library | Draws the map and tracks the robot's position on it | Reliable, and works with our 2D laser |
| **Nav2** | A navigation library | Plans paths, drives and avoids obstacles | The standard choice for ROS 2 |
| **YOLO11n** | A small, ready-trained object detector | Finds people in camera images | Fast enough without a graphics card, about 94 ms per image |
| **ONNX Runtime** | Runs trained AI models | Runs YOLO | Light, and needs no graphics card |
| **OpenCV** | An image-processing library | Finds coloured tanks and containers | Simple, fast and easy to explain |
| **scikit-learn** | A machine-learning library | Our **own trained model**, which judges whether a direction is safe | Quick to train and runs instantly |
| **Python 3.12** | Programming language | All our robot logic | Quick to write and test |
| **React, TypeScript, Three.js** | Website and 3D graphics tools | The mission viewer | Judges can watch in a normal browser |
| **rosbridge** | Connects ROS to a web page | The viewer's live tab | Lets the browser watch, but not control, the robot |
| **Docker** | Packages software with everything it needs | Runs Ubuntu 24.04, ROS and Gazebo on any computer | Same result on every machine |

### What is ours and what is not

| We built | We reused |
|---|---|
| The decision maker, memory, clue reasoning, exploration and camera-coverage logic | ROS 2, Gazebo, SLAM Toolbox, Nav2 |
| The trained "is this direction safe?" model and its training data | The YOLO11n person detector, **not trained by us** |
| The landmark detector's rules | OpenCV, scikit-learn, ONNX Runtime |
| The robot model, our main map and the random building generator | The "Standing person" figure from Gazebo Fuel |
| The scoring tools and the 3D viewer | React, Three.js |

YOLO11n comes from Ultralytics under the AGPL-3.0 licence. Say so if asked.

### Computer

Built and tested on a MacBook with an M3 chip and 8 GB of memory, in an Ubuntu 24.04 container with about 4 GB. Gazebo
draws its pictures on the processor, without a graphics card. It is also designed to run on Linux.

### Size of our code

About 8,000 lines of Python for the robot and tools, 3,900 lines of Python tests, and 1,600 lines for the viewer
(counted on 16 December).

---

## 5. The robot

A small two-wheeled robot, designed by us in `src/resq_robot_description/urdf/resq.urdf.xacro`.

| Part | Details |
|---|---|
| Body | 40 cm long, 30 cm wide; about 46 cm wide including the wheel guards |
| Driving | Two powered wheels and two small supporting balls; it can turn on the spot |
| Normal top speed | 0.22 m/s, about a slow walking pace |
| **Laser scanner (LiDAR)** | 360 measurements all around, 10 times a second, up to 10 m |
| **Colour and depth camera** | 640 × 480 pixels, about 69° wide view, mounted about 36 cm high |
| Contact sensor | On the body and wheel guards. **Used only for our testing; the robot never reads it** |

**Why two sensors?** The laser shows *where walls are*, all around. The camera shows *what things are*, but only in front.
The laser can map a room through its door without the camera having looked inside. That difference matters a lot
([coverage](#83-exploration-finding-new-places)).

Both the laser and the simulated wheels are realistic enough to cause errors. The laser has random noise, for example, and
the robot has to correct its own position while driving.

---

## 6. The worlds

### 6.1 Our main map

A damaged building of 14 × 10 m:

- a central corridor with the rescue base
- rooms A and B on the north side, and room C on the south side
- a **collapsed storage room that cannot be entered**
- three pieces of debris in the rooms and one in the corridor
- a **red tank** in the corridor and a **blue container** in room B
- **two survivors**, in rooms A and C

### 6.2 Random buildings ✅

A robot can look clever on one map because it was tuned for it. So we wrote a generator that builds a **new building from
a number, called a seed**. The same seed always gives the same building, so every result can be repeated.

| What changes | Range |
|---|---|
| Layout | 3–5 rooms, along a narrow corridor or a wide hall |
| Doors | 0.9–1.2 m wide |
| Survivors | 2–5 |
| Landmarks | 2–4 tanks or containers in red, blue, green or yellow |
| Debris | 2–5 pieces |
| Light | Day, dim or dusk |
| Clues | One for about half the survivors, always the farthest ones |

The generator also **checks that every building is fair**: every survivor can be reached and every clue is true.

### 6.3 Changes during a mission ✅

A box can drop into a corridor while the robot is driving, to imitate falling debris.

### 6.4 The robot never sees the answers

The true positions are kept in a separate file. The scorer reads it **after** the mission ends. The robot is given only
the time limit and the clue texts, and a test checks that no robot code uses the answer file. This matters because the
rules penalise hardcoded answers.

---

## 7. How the software fits together

```text
                        GAZEBO (building, robot, sensors)
                laser │            │ camera + depth      ▲ wheel commands
                      ▼            ▼                     │
              ┌──────────────┐  ┌──────────────────┐   ┌─┴───────────────┐
              │ SLAM Toolbox │  │    PERCEPTION    │   │      NAV2       │
              │ map+position │  │ people, landmarks│   │ paths, driving  │
              └──────┬───────┘  └────────┬─────────┘   └─▲───────────────┘
                     │ map               │ "person here" │ "go there"
                     ▼                   ▼               │
   ┌────────┐   ┌──────────┐      ┌─────────────┐        │
   │ OUR ML │──►│ EXPLORER │      │   MEMORY    │        │
   │ model  │   │ where    │      │ people,     │        │
   └────────┘   │ next?    │      │ landmarks,  │        │
                └────┬─────┘      │ clues,routes│        │
                     │            └──────┬──────┘        │
                     ▼                   ▼               │
              ┌──────────────────────────────────┐       │
              │         MISSION MANAGER          │───────┘
              │ decides what to do next          │
              └───┬──────────────────────────▲───┘
                  │ "may I rescue?"          │ "look here"
                  ▼                          │
          ┌────────────────┐  clue   ┌───────┴───────┐
          │ RESCUE ADAPTER │────────►│ CLUE RESOLVER │
          │ confirms       │         │ clue → place  │
          └────────────────┘         └───────────────┘
```

The programs, called *nodes*, run at the same time and send each other messages. There are eleven packages: one each for
messages, robot, simulation, start-up, memory, perception, exploration, clues, rescue, mission and machine learning.

### Design rules we followed

1. **Keep the thinking separate from ROS.** The logic is plain Python, so we can test hundreds of situations in seconds
   without starting the simulator.
2. **One owner for each fact.** Only perception says what was seen. Only memory stores it. Only the rescue adapter can
   confirm a rescue. Two parts can never disagree about whether someone was saved.
3. **The decision maker never freezes.** It never stops to wait. If an answer does not arrive in time, it moves on.
4. **Be honest in the records.** If the robot gives up on a place or cannot solve a clue, it says so and gives the reason.

---

## 8. Each part in detail

### 8.1 Mapping and position ✅

**SLAM Toolbox** draws the map from the laser, in squares of 5 × 5 cm, and works out where the robot is on it. Each square
is *free*, *occupied* or *unknown*.

**A problem we solved:** our simulated wheels touched the ground in the wrong place, so the robot thought it had turned
about 13% less than it had. Survivors ended up more than a metre from their true position. We corrected the wheel shape and
checked it against the simulator: 158.4° measured against 158.2° true.

### 8.2 Perception: people and landmarks ✅

**Finding people**
1. YOLO11n looks at about two images a second and marks people.
2. The depth camera measures how far away they are.
3. The robot combines this with its own position to place the person on the map.

The stored position was within about 0.13 m of the true one on average in a recent mission.

**Finding landmarks**
1. OpenCV looks for red, blue, green and yellow areas.
2. It checks the shape: a tank is tall and round, a container is wide and flat.
3. It ignores blobs that are too small, cut off, on the floor, or likely to be somebody's clothes.

**Protection against bad information**
- Images taken while turning quickly are skipped, because the position would be wrong.
- If a person is mostly hidden, no position is stored, because the depth could belong to the object in front.
- A landmark needs at least three sightings before it counts.

### 8.3 Exploration: finding new places ✅

The robot looks for **frontiers**: edges between known free space and the unknown. Each one gets a score:

> **score = size of the frontier − 0.5 × distance − danger penalty from our ML model**

Big, close and safe places come first.

**"Mapped" does not mean "searched".** This is one of our most important lessons. The laser can draw a whole room from the
doorway, so an early version called that room finished although **the camera had never looked inside**. In a dim test world
it failed to solve a clue for this reason. The robot now keeps a second record of what its **camera** has seen, and plans
extra viewpoints for the parts it has missed.

**Being sensible about small gaps.** It skips tiny slivers that no person could fit in, but never a real doorway. A place
that fails is tried again later, because the blockage may be temporary.

**Staying out of traps 🔄.** See [Section 15](#15-what-is-being-finished-tonight).

### 8.4 Memory ✅

The robot keeps a record of:

| It remembers | Including |
|---|---|
| **Survivors** | Position, how often seen, when last seen *up close*, evidence against, rescue status |
| **Landmarks** | Type, position, confidence, when first seen |
| **Clues** | What was said, who said it, status and reason |
| **Routes** | Where it drove and what failed |
| **Blocked places** | Where it could not get through; these expire after 2 minutes because things change |

**No double counting.** A new sighting within 0.8 m of a known person is treated as the same person. If it could be either
of two people, the robot logs it as unclear instead of guessing.

Memory is saved every 5 seconds, so most of it survives a crash.

### 8.5 Clue reasoning ✅

The robot understands eight relationships:

| Clue | What the robot does |
|---|---|
| **near**, **beside** | Searches a circle around the landmark |
| **north / south / east / west of** | Searches that side of it |
| **inside** | Finds the *room* around the landmark on its own map |
| **behind** | Searches the far side, as seen from where it first saw the landmark |

What happens next depends on its memory:

| Situation | Action |
|---|---|
| It knows the landmark | Goes back and searches there |
| It has not seen it yet | **Keeps the clue and continues exploring** |
| Two landmarks match | Says the clue is unclear and gathers more information. **It never picks one silently** |

A clue is only a hint. The person must still be seen by the camera and confirmed.

### 8.6 Navigation ✅

Nav2 plans each path on a map that includes current laser readings, so a new obstacle is avoided. If a goal fails, the
robot clears old data, retries, then tries something else.

In testing, we dropped a box in its path and it drove around it. When we closed off the corridor completely, it stopped
safely without touching the wall.

### 8.7 Rescue confirmation ✅

Reaching a person is not enough. The rescue adapter confirms only if the robot is **within 1.2 m** of the stored position.

**This is our own stand-in for the organisers' rescue interface**, and every message says so. When they give us theirs, we
replace one small part, and the rest of the robot stays the same. We have prepared the place for it, but it is **not
connected** (⚪).

---

## 9. The AI and machine learning

We use two models, for different jobs.

### 9.1 Our own trained model: "Is this direction safe?" ✅

| | |
|---|---|
| **Type** | Random forest: 120 decision trees that vote |
| **Input** | 18 values from the laser: closest and average distances and how crowded each side is, plus the direction being judged |
| **Answer** | **Safe, restricted or blocked** for forward, left and right |
| **Training data** | 14,400 examples from 400 random simulated rooms. We made it ourselves, with our own 2D simulator |
| **Testing** | On 100 rooms that were **not** used for training |
| **Accuracy** | **88.7%** (average F1 score 0.854) |
| **Best at** | Blocked directions: it finds 94% of them, and when it says "blocked" it is right 99% of the time |
| **Weakest at** | "Restricted": it finds about 65% of them |

**What it changes:** it lowers the score of risky directions when the robot chooses where to explore.

**Why it does not drive:** Nav2 keeps the final say on avoiding obstacles. A wrong prediction can cost time, but it cannot
make the robot hit a wall.

**Be honest about this:** we have **not measured how much it improves missions**. We built the comparison (model on against
model off) but have not run it.

### 9.2 The person detector: YOLO11n ✅

A ready-made model trained on everyday photos. We did not train it. Around it we built depth measurement, map positions,
repeated-sighting checks and the evidence rule below.

### 9.3 How we stopped false rescues 🧪

**What went wrong.** In one random building, YOLO thought a **yellow tank was a person**, from 4–8 m away. Up close, the
robot correctly saw a tank, but it still accepted the old sighting. It "rescued" a tank.

**The new rule.** A rescue may be requested only if:

1. the robot saw a person there from **within 2.5 m**,
2. during the approach, or at most 10 seconds before it began, and
3. there is not repeated close-up evidence that the object is really a landmark.

**The result.** We repeated the same mission. The robot rescued all 4 real people, and gave up on the tank.

**Then a review found the opposite risk.** Our first version could have given up on a *real* person if the robot was
delayed on the way. We corrected that too. The corrected version passes its tests and review, and still needs a full
mission.

This is a good story for judges: we found a serious mistake by testing in new buildings, understood it, fixed it, and
checked that the fix did not cause a new problem.

---

## 10. The decision maker

The mission manager is a *state machine*: the robot is always in one clear state, with a recorded reason for every change.

```text
 START ─► EXPLORING ─► sees a person ─► APPROACHING ─► VERIFYING ─► ASKING FOR CONFIRMATION
              ▲                                                              │ confirmed
              │                                                              ▼
              │          no clue                                        NEXT TASK?
              ├───────────────────────────────────────────────────────────┤  │ clue
              │                                                           │  ▼
              │      landmark unknown: keep the clue, explore             │ PROCESSING CLUE
              ├────────────────────────────────────────────────────────── │ ─┤ landmark known
              │                                                           │  ▼
              └──────────── SEARCHING THE CLUE AREA ◄──────────────── GOING BACK TO LANDMARK
                                                                          │
                    nothing left, or time is short ◄──────────────────────┘
                                   │
                                   ▼
                          RETURNING TO BASE ─► MISSION COMPLETE
```

There are sixteen states in total, including recovery from driving problems and a safe stop.

**Time.** A mission lasts at most 15 minutes of simulated time. The robot keeps back at least 2 minutes, or more if it is
far away, to get home.

**Going home can be interrupted.** If it sees somebody on the way back, it helps them first. Only the final "out of time"
return cannot be interrupted.

**When it cannot get home,** it stops safely, saves everything and says so.

---

## 11. Safety

| Protection | State |
|---|---|
| Plans around obstacles seen by the laser | ✅ |
| Only the rescue adapter can mark somebody as rescued | ✅ |
| Rejects rescue requests from too far away or for unknown people | ✅ |
| Needs close camera evidence before a rescue | 🧪 |
| Saves time for the journey home | ✅ |
| Counts body contacts with a tested sensor, for evaluation | ✅ |
| Keeps away from people it has found | 🔄 |
| Avoids gaps it cannot leave | 🔄 |

**Why distance from people matters.** The robot's body never registered a contact in our random-building missions. But our
sensor does not cover the wheels. From the recorded path, we estimate that **a wheel probably crossed the base a survivor
stands on**, in all four missions in building 1. In one, the gap to the person's legs was close to zero, and contact cannot
be ruled out. We found this ourselves and report it openly.

**Privacy.** Everything runs on the local computer. Camera images are not saved or sent anywhere.

**People still matter.** A real rescue robot would need a human to approve each rescue, a pause button and a hardware
emergency stop. We do not have those, and we say so.

More detail: `docs/safety_and_ethics.md`.

---

## 12. The 3D viewer ✅

A website that shows what the robot knows. It is not the Gazebo picture.

**Live tab:** the growing map, robot, laser, planned path, people, landmarks and events, while a mission runs.

**Replay tab:** any finished mission, with a timeline, event log and automatic checks. It can also show the true positions
beside the robot's own, so anyone can see how accurate it was.

The web page **can only watch**. It cannot send commands to the robot.

---

## 13. How we test it

| Level | What we do |
|---|---|
| **1. Unit tests** | More than 330 small tests of the logic, run in seconds |
| **2. Exploration simulator** | Hundreds of simple random buildings, to check that no room is skipped |
| **3. Full missions** | Gazebo with everything running, 10–15 minutes each |
| **4. Independent review** | A separate reviewer tries to break each change before it is accepted |

**Automatic scoring.** After each random-building mission, a program compares the robot's records with the truth: real and
false rescues, clues, contacts, coverage, time and whether it returned.

**Failed missions stay in the results.** They cannot be deleted or quietly repeated.

### Real problems this found

| Problem | How we found it | What we did |
|---|---|---|
| Robot misjudged its turns | Compared with the simulator | Corrected the wheels |
| Only 25% of images could be placed on the map | Counted skipped images | Moved position tracking to its own thread: 96% |
| Rooms "searched" without being looked into | A dim world | Added camera coverage |
| Rooms skipped in 7 of 60 simulated buildings | Review | New reachability rule: 0 of 60, and 0 of 120 new ones |
| A tank "rescued" as a person | Random building | Close-evidence rule |
| Robot trapped in a narrow gap | Reading a slow mission's log, then 20 trials | Being fixed |
| Wheels too close to people | Review of recorded paths | Planned |

---

## 14. Results so far

All in Gazebo, on 16 December. These show what happened, **not a success rate**.

### Main map and its variations

| Mission | World | Rescued | Clue | Home | Time | Note |
|---|---|---|---|---|---|---|
| `gen_003` | Main | 2 of 2 | Solved | Yes | 627 s | |
| `gen_mirror_001` | Mirrored | 2 of 2 | Solved | Yes | 618 s | |
| `gen_dusk_002` | Dim light | 2 of 2 | Solved | Yes | 585 s | |
| `rwe_default` | Main | 2 of 2 | Solved | Yes | 801 s | Got stuck in a gap; the time limit sent it home |
| `fix_default` | Main | 2 of 2 | Solved | Yes | 521 s | With the false-rescue fix |
| `review_live_001` | Main | 2 of 2 | Not solved | Yes | 655 s | With the fix; watched live |

### Random buildings

| Mission | Building | Rescued | False rescues | Home | Time | Note |
|---|---|---|---|---|---|---|
| `ev_smoke_rw_0001` | 1, dim | 4 of 4 | 0 | Yes | 617 s | |
| `ev_accept_rw_0001` | 1, dim | 4 of 4 | 0 | Yes | 601 s | |
| `ev_accept_rw_0002` | 2, dusk | 2 of 2 | 0 | Yes | 623 s | |
| `ev_block_rw_0001` | 1, box dropped | 4 of 4 | **1** | Yes | 854 s | **The yellow tank** |
| `ev_fix_block_rw_0001` | 1, box dropped | 4 of 4 | 0 | Yes | 768 s | Same test after the fix |
| `ev_fix_new3_rw_0003` | 3, dusk | 2 of 2 | 0 | Yes | 620 s | Never used before |

**What we can say:** in these 12 missions, the robot rescued every survivor and returned home every time. It made one false
rescue, before the fix.

**What we must add:**
- These are only three different random buildings, and building 1 was used four times.
- The code changed between missions, so they did not all test the same version.
- In the random buildings, a clue **never led to a new rescue**: exploring usually found the person first. Clue-led rescues
  are shown on our main map.
- Earlier development missions include failures: some rescued only one person, and one did not get home. They are in
  `docs/acceptance_matrix.md`.

### Older missions look faster. Why?

Early missions took about 220 seconds because the robot was told to stop after two rescues. That is not realistic, because
rescuers do not know how many people are inside. It now searches the whole building.

---

## 15. What is being finished tonight

Estimated at about 3 hours in total from 22:35. The order matters: if time runs out, the last items move to
[Known limits](#16-known-limits).

| # | Work | What will be different | How we will check it | State |
|---|---|---|---|---|
| 1 | **False-rescue fix, final version** | Rejects false people without losing real ones | Full mission | 🧪 Reviewed; mission still to fly |
| 2 | **Keep out of narrow gaps** | While driving, it keeps checking its destination as the map fills in, and turns away if it is too tight. It also gives up on a goal after 40 s without progress | Simulated buildings, then missions | 🔄 Being written |
| 3 | **Final test** | All fixes together on one version | All unit tests and full missions | 🔄 |
| 4 | **Backup video and saved version** | A recording in case the live demo fails | Watch it through | 🔄 |
| 5 | **Safe distance from people** | Paths near people become "expensive", so the robot goes around them | Missions that measure the distance | 🔄 Only if 1–4 are done |

### Why the narrow gap is dangerous

Beside the blue container there is a gap about 72 cm wide. The robot needs about the same space once safety margins are
included, so it can drive in but may not be able to turn or reverse out.

We drove it into that gap on purpose, 20 times. It got stuck and stayed stuck **18 times**. Changing two navigation
settings did not help. So the solution is **not to enter**, instead of trying to escape.

### How the safe distance will work

A soft "keep away" ring will be drawn around every known person. It is **never a solid wall**: if somebody stands in the
only doorway, the robot can still pass. The aim is at least 0.60 m between the robot's centre and the person wherever
there is room.

---

## 16. Known limits

Say these openly. Judges trust a team that knows its own weaknesses.

**Robot behaviour**
- A clue search can end too early. In `review_live_001` it stopped 5 seconds before the robot recognised the person in that
  area. The person was still rescued, but the clue was not credited. *(Found tonight. Not being fixed yet.)*
- In large buildings, the time limit may end the search before everything is seen.
- A doorway blocked for more than about 4 minutes can be missed. The log says when it gives up.
- Doors wider than about 1.3 m do not count as separating two rooms, which affects "inside" clues.
- If a false person is seen *from close up*, on something that is not a landmark, it could still be accepted.
- A real person can still be missed, for example if only their legs are visible.

**Testing**
- Only three random buildings so far.
- One kind of person: an adult, standing still. Not tested with people lying down, children, wheelchairs, or different
  skin tones and clothing.
- We have not measured how much our ML model helps.
- Wheel contact is estimated, not measured.

**Not included** ⚪
- The organisers' rescue interface, which we have not received.
- A physical robot, stairs, uneven ground or moving people.
- Understanding free speech. Clues use a fixed list of words, as the brief allows.
- Entry through the public SparkX team kit, which uses a different rover and world. This project does not run in it.

Full list: `docs/assumptions_and_limitations.md`.

---

## 17. How it matches the judging criteria

| Area | Weight | What we show | Where we could lose marks |
|---|---|---|---|
| **Task completion** | 30% | Rescues, a clue-led search, return to base | Clue credit, as explained above |
| **Navigation and control** | 20% | Own map, revisiting places, avoiding dropped obstacles | Narrow gaps and distance from people, unless finished tonight |
| **Core technical work** | 20% | YOLO, OpenCV, our own trained model, memory, eight clue types | YOLO is not trained by us, and our model's benefit is not measured |
| **ROS integration** | 10% | Separate packages, clear messages, live recovery | |
| **Robustness** | 10% | Random buildings, three light levels, dropped obstacles | Few missions |
| **Documents and demo** | 10% | This guide, saved evidence, live viewer, replays | Practise the explanation |

**Rules to respect**
- **AI tools are banned during live rounds** unless the judges allow them. Do not use them after your round begins.
- **The work must be your own.** AI tools helped write much of this project. Ask the organisers how to declare that, and
  make sure every team member can explain the parts they present.

---

## 18. How to run it

You need Docker, about 10 GB of free space and, the first time, an internet connection.

```bash
cd ~/iitb-26

# First time only
scripts/setup_environment.sh        # builds the Ubuntu + ROS + Gazebo image, about 6 minutes
scripts/fetch_person_model.sh       # gets the YOLO model
scripts/build.sh                    # builds our code
(cd viewer && npm install)          # prepares the viewer

# Start a mission with live view: use a NEW name every time
scripts/launch_demo.sh final_demo_01 rosbridge:=true

# In a second terminal, start the viewer
cd ~/iitb-26/viewer && npm run dev
```

Open the address it prints, choose **Live** and press **Connect**.

**Afterwards**

```bash
docker stop resq_demo                                   # stop the mission
python3 scripts/export_replay.py runs/final_demo_01     # add it to the Replay tab (needs numpy and Pillow)
```

**Other useful commands**

```bash
scripts/run_unit_tests.sh                                                    # all unit tests
python3 scripts/eval/run_batch.py --batch mytest --seeds 4                   # new random building, scored
python3 scripts/eval/run_batch.py --batch mybox --seeds 1 --block-at 60      # drop a box after 60 seconds
```

**If something goes wrong**

| Problem | Try |
|---|---|
| "Name is already in use" | `docker stop resq_demo`, then start again |
| It refuses to start | Use a mission name you have not used before |
| The viewer will not connect | Check that you added `rosbridge:=true` |
| Very slow | Close other programs. Run only one mission at a time |
| Anything else | `docs/troubleshooting.md` |

---

## 19. Demo plan

### The day before

- Run the full demo on the laptop you will take, **with Wi-Fi off**.
- Save the backup video on the laptop and on a USB stick.
- Charge the laptop and pack the charger.

### Five-minute presentation

A full mission takes about 10 minutes, so **start it before you begin talking**, and use a replay for the rest.

| Time | Show | Say |
|---|---|---|
| 0:00 | Title | "After a disaster, rescuers may have no map. Our robot goes in alone, finds people and uses their clues to find others." |
| 0:30 | Live tab | "It started with no map. Everything you see, it has discovered by itself." |
| 1:15 | First rescue | "It drives close, checks again with the camera, and only then asks for confirmation." |
| 2:00 | Clue, in a replay | "It is told: beside the red tank. It already remembers the tank, so it goes back." |
| 3:00 | `ev_block`, then `ev_fix_block` | "In a new building it mistook a tank for a person. We fixed it. Same building, and now the tank is rejected." |
| 4:00 | Results table | "Here is what we tested, including what went wrong." |
| 4:30 | Closing | "What we would improve next, and what it would need to help real rescuers." |

### If the live demo fails

Stay calm, say what happened, and switch to the replay or video. **Never say that a recording is live.**

---

## 20. Questions judges may ask

**How does it know where to go without a map?**
The laser draws a map as it moves. It looks for edges between known and unknown space, and scores them by size, distance
and safety.

**What did you train yourselves?**
A random forest that judges whether a direction is safe, restricted or blocked. We made the training data with our own
simulator. It scored 88.7% on rooms it had never seen.

**Did you train YOLO?**
No. We use the ready-made YOLO11n model. Our work is everything around it: distance, map position, repeated sightings and
the rule that rejects false people.

**Does your ML model really help?**
It changes which place the robot explores next, and you can see that in the log. We have not measured how much it improves
whole missions.

**What happens if the robot hears a clue about something it has not seen?**
It keeps the clue, continues exploring, and uses it when it finds the landmark.

**What if there are two red tanks?**
It says the clue is unclear and gathers more information. It never guesses silently.

**How do you avoid counting one person twice?**
A sighting within 0.8 m of a known person updates the same record.

**Did you hardcode the positions?**
No. The robot never reads the true positions, and a test checks this. We also test it in random buildings that did not
exist when we wrote the code.

**What is the biggest mistake it made?**
It once "rescued" a yellow tank. Then explain Section 9.3.

**Is it safe around people?**
Not enough for the real world. We measured that it sometimes passes too close. *(Then say whether the safe-distance fix
was finished.)*

**What is simulated?**
Everything, including the rescue confirmation, which stands in for the organisers' interface.

**What would you do next?**
Test in many more buildings, train the detector on disaster scenes and different people, then move to a real robot.

**Did you use AI tools?**
Answer truthfully: yes, AI tools helped write code, tests and documents. Then explain the design decisions and how you
checked the results.

---

## 21. Facts to remember

| Fact | Value |
|---|---|
| Time limit for a mission | 15 minutes |
| Usual mission time | about 9–13 minutes |
| Normal top speed | 0.22 m/s |
| Laser | 360 measurements, 10 m range |
| Map detail | 5 cm squares |
| Person detection | about 2 images a second |
| Distance for a rescue | within 1.2 m |
| Close evidence needed | within 2.5 m |
| Our ML model | 120 trees, 18 inputs, 3 answers, 88.7% accuracy |
| Clue types | 8 |
| Landmark types | 8: four colours × tank or container |
| Unit tests | more than 330 |
| Random buildings tested | 3 |

---

## 22. Glossary

| Word | Meaning |
|---|---|
| **ROS 2** | Software that lets many robot programs talk to each other |
| **Node** | One running program in ROS |
| **Gazebo** | The 3D simulator with physics and sensors |
| **SLAM** | Drawing a map while working out where you are on it |
| **LiDAR** | A laser that measures distances all around |
| **Nav2** | The ROS software that plans paths and drives |
| **Frontier** | The edge between explored and unexplored space |
| **Landmark** | A recognisable object, such as a red tank |
| **Semantic memory** | A memory of what things *are*, not just where walls are |
| **YOLO** | An AI model that finds objects in pictures |
| **Random forest** | Many simple decision trees that vote |
| **F1 score** | One number combining how many things a model finds and how often it is right |
| **State machine** | A program that is always in one clear state, with rules for changing |
| **Adapter** | A replaceable part that connects to somebody else's system |
| **Seed** | A number that always creates the same random building |
| **False rescue** | Reporting a rescue where there is no real person |
| **Stale** | A record the robot no longer trusts |

---

## 23. Where everything is

| Place | Contents |
|---|---|
| `src/resq_mission_manager` | The decision maker |
| `src/resq_semantic_memory` | Memory |
| `src/resq_perception` | Finding people and landmarks |
| `src/resq_exploration` | Choosing where to explore, camera coverage |
| `src/resq_clue_resolver` | Understanding clues |
| `src/resq_rescue_adapter` | Rescue confirmation |
| `src/resq_ml_navigation` | Our trained model, its data and training |
| `src/resq_simulation` | Our map and the random building generator |
| `src/resq_robot_description` | The robot |
| `src/resq_bringup` | Start-up and all settings (`config/resq.yaml`) |
| `src/resq_interfaces` | The messages between programs |
| `scripts/` | Commands to build, run, test and score |
| `viewer/` | The 3D website |
| `docs/` | Documents, evidence and this guide |
| `runs/<mission name>/` | What each mission saved: map, memory, summary and log |

**Read next:** `docs/architecture.md` (design), `docs/evaluation.md` (testing), `docs/acceptance_matrix.md` (every
requirement and its evidence), `docs/safety_and_ethics.md`, `docs/demo_script.md`.
