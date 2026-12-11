# br_stack style guide (E12 / Robot Club KMITL house style)

Goal: every file under `src/br_stack` should read like the rest of the E12 code base
(`iRob_bot_ros2`, `robotclub_playground2026`, `wlr722z_ros2`, `cartographer_e12` patches): plain, compact,
written by a person who knows the robot. Copy the conventions, never the accidents (typos, CRLF, dead code).

References are `repo/path:line` at the upstream `HEAD` (use `git -C ws/src/<repo> show HEAD:<path>` for files that
carry local patches). Abbreviations: `IRB` = `iRob_bot_ros2`, `RCP` = `robotclub_playground2026`, `WLR` = `wlr722z_ros2`.

## 1. Package layout

```
br_<name>/
	CMakeLists.txt
	package.xml
	README.md                 one per package (section 9)
	include/br_<name>/*.hpp   only for libraries and multi-file nodes (RCP include/nav_behavior/nav_behavior.hpp)
	src/*.cpp                 one file per node is fine (IRB irob_maneuv3r/src/iRob_maneuv3r_tracker.cpp)
	params/<node>.yaml        ROS parameters (IRB irob_maneuv3r/params/irob_maneuv3r_tracker.yaml)
	config/*.yaml             field / planner data that is not ROS params (our br_core/config, keep it)
	launch/*.launch.xml       XML only (our rule; E12 uses Python, we do not)
	test/test_<thing>.cpp     gtest only
```
- No Python anywhere in br_stack (no `*.py`, no `setup.py`, no `launch.py`, no pytest). Shell scripts, YAML, XML,
  Lua and the web front-end (HTML/JS/CSS) are fine.
- Line endings LF. Several IRB files are CRLF (e.g. `IRB irob_controller/src/iRob_controller.cpp`): an accident, do not copy.

## 2. Formatting

- Indent with TABS (tab width 4) in C++, CMake lists and Lua: `IRB irob_maneuv3r/src/iRob_maneuv3r_tracker.cpp:52-62`,
  `IRB irob_maneuv3r/CMakeLists.txt:24-37`. YAML and XML use spaces (YAML must), 4 spaces in params
  (`IRB irob_maneuv3r/params/irob_maneuv3r_tracker.yaml:1-8`), 2 in package.xml.
- Braces attached, no space before `{` and no space after `if`/`for`/`while`/`switch`:
  `if(irob_getPose() < 0)` (`IRB .../iRob_maneuv3r_tracker.cpp:606`), `}else if(...){` (`RCP src/nav_behavior/nav_behavior.cpp:65`),
  `class irob_rbc_maneuv3r_tracker : public rclcpp::Node{` (`:50`), `void irob_pub_stat(std::string stat_msg){` (`:287`).
- Access specifiers indented one tab, members one tab too (`RCP include/nav_behavior/nav_behavior.hpp:25-56`).
- Long calls are broken one argument per line, closing `);` back at the statement indent; this is THE look of the
  code base (`IRB irob_controller/src/iRob_controller.cpp:84-87`, `:168-175`):
  ```cpp
  	RCLCPP_INFO(
  		this->get_logger(),
  		"Publishing goal pose with %zu points",
  		pathMsg.poses.size()
  	);
  ```
  Short calls stay on one line (`RCLCPP_WARN(this->get_logger(), "Goal canceled!");`, `IRB .../iRob_maneuv3r_tracker.cpp:283`).
- Column-aligned assignments with tabs are welcome in message filling (`IRB iRob_controller.cpp:223-234`, the `robotOdom` block)
  and in `#define` tables (`WLR src/wlr_ros2.cpp:35-56`). Not required elsewhere.
- Line length: no hard limit, keep under ~120 where it is easy.
- One blank line between logical groups, `declare_parameter`/`get_parameter` pairs separated by blank lines
  (`IRB iRob_controller.cpp:89-108`). Trailing whitespace: remove (E12 has lots; do not copy).

## 3. Files, banners, header guards

- Every `.cpp` starts with a 2-3 line banner, then includes grouped under short comments:
  ```cpp
  // BR autonomy node, runs the match behavior tree
  // Robot Club KMITL (RB27) BR team
  ```
  Pattern from `IRB .../iRob_maneuv3r_tracker.cpp:1-2`, `WLR src/wlr_ros2.cpp:1-2`, `IRB irob_interface/src/iRob_interface.cpp:1-2`.
  Do NOT put a real person's name (e.g. TinLethax) on code they did not write; use the team line above.
- Include groups with a one-line label: `// ROS2 RCLCPP`, `// Nav lib`, `// tf2 lib`, `// iRob command message`
  (`IRB .../iRob_maneuv3r_tracker.cpp:9-40`). Std headers first, then ROS, then ours.
- Header guards, no `#pragma once`: `#ifndef BR_<PKG>_<FILE>_HPP` / `#define` same / `#endif` at the end
  (`IRB irob_trajectory_maker/include/irob_trajectory_maker/irob_trajectory_maker_panel.hpp:1-2`,
  `IRB irob_controller/include/iRob_controller/iRob_holonomic.hpp:1-2`). The guard in `RCP nav_behavior.hpp:1-2`
  has a typo (`HAV_BEHAVIOR_HPP`); never copy that. For br packages the prefix already contains BR:
  `br_core/grid.hpp` -> `BR_CORE_GRID_HPP`, `br_bt/nodes/motion.hpp` -> `BR_BT_MOTION_HPP`.
- Section separators inside a long `.cpp`, exactly like `RCP nav_behavior.cpp:99-103`:
  ```cpp
  /*
  *
  * Nav behavior node code
  *
  */
  ```
  and short in-class markers like `/* PARAMETERS */` (`IRB .../iRob_maneuv3r_tracker.cpp:93`), `// Pub`, `// Sub` (`:54`, `:64`).

## 4. Naming

ROS node code (classes deriving `rclcpp::Node`, their members):
- Publishers `pub<What>` and subscriptions `sub<What>`: `pubMotion`, `subPath`, `pubCarrotMark` (`IRB .../iRob_maneuv3r_tracker.cpp:56,66,87`),
  `pubIrobCmd`, `subIrobStat` (`RCP nav_behavior.hpp:29,33`), `pubCloudScan` (`WLR wlr_ros2.cpp:84`).
- Message buffers kept as members: `<what>Msg` or `msg<What>`: `statMsg`, `pathMsg` (`:62,68`), `msgCloud` (`WLR :86`), `pubPathMessage` (`RCP nav_behavior.hpp:39`).
- Plain-data members with a type prefix (embedded-C habit of the authors): `s` string `sIrobStatMsg` (`RCP nav_behavior.hpp:30`),
  `i32` `i32NavCount` (`RCP nav_behavior.hpp:81`), `u16` `u16PointPktCount` (`WLR wlr_ros2.cpp:89`), `f32` `f32MinTimeToStop`
  (`IRB .../iRob_maneuv3r_tracker.cpp:135`), `u32` `u32LookaheadFeedforwardPoints` (`:112`), `b` for bool (ours, e.g. `bMatchMode`),
  `f64` for double (ours). Locals stay short snake_case or camelCase (`diff_x`, `tempPose`).
- Parameter-group structs: `typedef struct{ ... }tWalkParameters;` with a `t` prefix, instance `tWalkControlParameters`
  (`IRB .../iRob_maneuv3r_tracker.cpp:103-115`). New code may write `struct tNavParameters{ ... };`.
- Node methods carry a short module prefix: `nav_setup`, `nav_treeTick`, `nav_irobManeuv3rStatCallback`
  (`RCP nav_behavior.hpp:46-52`), `irob_getPose`, `irob_pub_stat`, `irob_updateCarrot` (`IRB .../iRob_maneuv3r_tracker.cpp:287,293,629`).
  Ours: `br_` in br_autonomy (`br_worldPublish`), `traj_` in br_traj, `fake_` in br_fake_hw, `web_` in br_web.
- Node class names: either E12 snake form `br_rbc_traj : public rclcpp::Node` (like `irob_rbc_ctrl`, `IRB iRob_controller.cpp:36`)
  for single-file nodes, or CamelCase `BrAutonomyNode` for nodes with a header (like `NavBehaviorNode`, `RCP nav_behavior.hpp:25`).
- Library code that is not a ROS node (br_core, br_bt, br_sim): keep the existing API (namespace `br`, CamelCase types,
  camelCase functions, snake_case fields). The E12 plug-in code does the same kind of plain C++ (`IRB iRob_holonomic.hpp:7-25`
  plain `typedef struct` + snake_case). Do not rename library APIs just for prefixes: only formatting and comments.
- ROS names: topics, params and frames snake_case (`irob_cmd`, `irob_stat`, `map_frame_id`, `robot_frame_id`,
  `IRB .../iRob_maneuv3r_tracker.cpp:95-98`). Frame params end in `_frame_id`.
- Constants: `#define LOOP_TIME_MIL 50 // 50 millisec -> 20Hz` style for loop periods
  (`IRB .../iRob_maneuv3r_tracker.cpp:42-44`, `IRB iRob_controller.cpp:33-34`); `constexpr` is fine for typed constants.

## 5. ROS node patterns

- Constructor: startup log, then params, pubs, subs, timer, final log (`IRB iRob_controller.cpp:84-181`):
  ```cpp
  	br_rbc_traj() : Node("br_traj"){
  		RCLCPP_INFO(
  			this->get_logger(),
  			"Robot Club Engineering KMITL : Starting BR trajectory maker..."
  		);

  		declare_parameter("points_per_meter", 20.0);
  		get_parameter("points_per_meter", f64PointsPerMeter);
  		...
  		RCLCPP_INFO(
  			this->get_logger(),
  			"BR trajectory maker started!"
  		);
  	}
  ```
  The banner string `"Robot Club Engineering KMITL : Starting ..."` is used by every E12 node
  (`IRB iRob_controller.cpp:86`, `IRB .../iRob_maneuv3r_tracker.cpp:140`, `RCP nav_behavior.cpp:113`). Use it once per node.
- Subscriptions and timers with `std::bind` + placeholders, not lambdas, when the callback is a member
  (`IRB iRob_controller.cpp:146-175`, `RCP nav_behavior.cpp:127-143`). A short lambda is OK for a one-line service/async callback.
- Timer period from the `LOOP_TIME_MIL` define (`IRB iRob_controller.cpp:168-170`). Our tick is 50 ms (CPU rule), never 10 ms.
- `main()` is always the same five lines (`IRB iRob_controller.cpp:281-286`, `IRB .../iRob_maneuv3r_tracker.cpp:758-763`):
  ```cpp
  int main(int argc, char **argv){
  	rclcpp::init(argc, argv);
  	auto brTraj {std::make_shared<br_rbc_traj>()};
  	rclcpp::spin(brTraj);
  	rclcpp::shutdown();
  }
  ```
- Status strings on `irob_stat`: `starting`, `done`, `failed`, `canceled` (`IRB irob_maneuv3r/README.md`; spell "canceled" right).
- `this->get_logger()` inside node classes (`IRB` everywhere), `node_instant_->get_logger()` style from BT nodes (`RCP nav_behavior.cpp:15-18`).

## 6. Logging wording

Short, plain English, first word capitalized, `!` only for terminal events, no trailing period:
`"Goal reached!"` (`IRB .../iRob_maneuv3r_tracker.cpp:697`), `"Goal canceled!"` (`:283`), `"Finished Navigation"`,
`"Navigation Failed"` (`RCP nav_behavior.cpp:192,198`), `"Could not transform %s to %s: %s"` (`:304-310` region),
`"Using plugin : %s"` (`IRB iRob_controller.cpp:118-122`). Use `%zu` for size_t (RCP used `%d`, a bug).
Debug chatter goes to `RCLCPP_DEBUG` (`IRB .../iRob_maneuv3r_tracker.cpp:680-684`). No log spam in 20 Hz loops:
use `RCLCPP_*_THROTTLE` if a message can repeat.

## 7. Comments

- Short, one line above the thing, tone of an engineer's note: `// Forward euler integration (1st order integration)`
  (`IRB iRob_controller.cpp:208`), `// Calculate Heading` (`IRB .../iRob_maneuv3r_tracker.cpp:614`),
  numbered steps for a loop body `// 1. Get current robot position by looking up transform` ... `// 5. Update next setpoint` (`:605-647`).
- Trailing comments for units and magic numbers: `#define SERIAL_BAUD 3125000 // 3.125MBaud RS485` (`WLR wlr_ros2.cpp:37`).
- No Doxygen (`///`, `/** */`, `@brief`, `@param`, `\return`), no walls of text in headers explaining the design, no
  "This function ..." sentences, no restating the code. If a choice needs justification, one line plus a pointer:
  `// see docs/design.md D6.3`. Keep such pointers rare (a few per file at most).
- Thai comments are acceptable if that is what the team writes; English is the default (all E12 code is English).
- Commented-out experiments (`//xyz_angular = ...`, `IRB iRob_controller.cpp` odometry block) are normal in E12 but do not
  leave dead code in ours.

- Tone (user request): simple, short, plain English, like the E12 authors: basic words, short sentences, no fancy
  vocabulary, no essays. Examples from E12: `// Copy the irob status sting.` (RCP nav_behavior.cpp:151, typo not copied),
  `// Helper` (RCP nav_behavior.hpp:22), `// Wall timer to tick the tree` (RCP nav_behavior.hpp:41), `// Pub`, `// Sub`.
  Real warnings stay, but short: `// this is a guess, check on the robot`. Do not add grammar mistakes on purpose.
  Same tone for log messages, XML/YAML/CMake comments. Comment lines max 90 chars; `/* */` only for the 5-line
  section banner. READMEs and docs stay normal technical English.
- BT pattern (user request): like RCP nav_behavior: actions `XxxAction : public BT::StatefulActionNode` with
  `onStart`/`onRunning`/`onHalted` and a pointer to the owner (`node_instant_` in E12; in br_bt the ROS-free backend),
  the ROS node class `XxxNode : public rclcpp::Node` with prefixed methods (`nav_createBehaviorTree`, `nav_treeTick`),
  actions registered with `registerBuilder` + `BT::NodeBuilder` lambdas (RCP nav_behavior.cpp:163-173).

## 8. Params and launch

- `params/<node>.yaml`, top key = node name, `ros__parameters:`, 4-space indent, groups with a `#` comment
  (`IRB irob_maneuv3r/params/irob_maneuv3r_tracker.yaml:1-31`).
- Each parameter: `declare_parameter("name", default);` then `get_parameter("name", member);` (`IRB iRob_controller.cpp:89-108`).
- Launch is XML, minimal, one comment line on top, an `arg` for the param file like the E12 `*_param_dir` argument
  (`IRB irob_launcher/launch/irob_maneuv3r_tracker.launch.py:12-31`):
  ```xml
  <!-- BR trajectory maker launcher -->
  <launch>
  	<arg name="br_traj_param_dir" default="$(find-pkg-share br_traj)/params/br_traj.yaml"/>
  	<node pkg="br_traj" exec="br_traj" name="br_traj" output="screen">
  		<param from="$(var br_traj_param_dir)"/>
  	</node>
  </launch>
  ```

## 9. CMake, package.xml, README

- CMake like `IRB irob_maneuv3r/CMakeLists.txt`: `cmake_minimum_required(VERSION 3.8)`, `# find dependencies`, a
  `set(<pkg>_dependencies ...)` list (`:24-37`), `add_executable(` / `ament_target_dependencies(` with tab-indented args,
  `install(TARGETS ... DESTINATION lib/${PROJECT_NAME})`, `install(DIRECTORY params launch DESTINATION share/${PROJECT_NAME})`.
  Do NOT copy `set(CMAKE_BUILD_TYPE ...)`/`set(CMAKE_CXX_FLAGS ...)` (`RCP CMakeLists.txt:4-6`): our CPU rule forbids it;
  use `add_compile_options(-Wall -Wextra -Wpedantic)` and `set(CMAKE_CXX_STANDARD 17)`.
- package.xml format 3, one-sentence description, maintainer as now (`tonklabaa2548@gmail.com`), license kept.
- README.md per package, shape of `WLR README.md` and `IRB irob_maneuv3r/README.md`: `# name`, one paragraph,
  `Build :` / `Run :` blocks, then for nodes `## Related ROS topics` / `### Subscribed topics` / `### Published topics` /
  `## Parameter .yaml configurations` bullet lists, `# TODO` at the end if there is one. Keep it short; no badges, no tables
  of contents.

## 10. Tests

gtest only (`ament_add_gtest`), `test/test_<thing>.cpp`, test names CamelCase (`TEST(TrajMaker, YawUnwrap)`), small fixtures,
no sleeps longer than needed, deterministic seeds. Integration tests that need several processes: a gtest that spins
the nodes in-process (preferred) or a shell script driven by `add_test`. No `launch_testing` Python.

## 11. Humanizer checklist (run on every file before handing it in)

1. Banner is 2-3 short lines, no design essay. Header has a guard, not `#pragma once`.
2. No Doxygen blocks, no `@param`, no "This class is responsible for ...". A comment says *why* or names the step.
3. No comment restates the next line (`// increment i`). No "Note:"/"IMPORTANT:" shouting.
4. No generic names: `data`, `result2`, `helper`, `manager`, `util`, `handleThing`, `processData`. Name by robot meaning
   (`pubWorld`, `sIrobStatMsg`, `nav_sendPath`).
5. Node members follow section 4 prefixes; library code keeps its API.
6. Logs read like the E12 ones (section 6); one startup banner per node; no emoji, no ASCII art, no "Successfully ...!".
7. No uniform over-engineering: no needless `explicit`/`noexcept`/`[[nodiscard]]` sprinkled everywhere, no factory-of-factories,
   no `Impl` pimpl unless it hides an optional dependency.
8. Consistent quirks are OK (one-argument-per-line calls, aligned `#define`s, `this->`), but never copy their typos
   (`HAV_BEHAVIOR`, `calceled`, `fram`, `simultaenous`), CRLF, trailing spaces or dead code.
9. No marketing words or AI tells in comments/README: "robust", "seamless", "comprehensive", "leverage", "elegant", "ensure that".
10. README per package exists and is short. Docs in `ws/docs` may be longer; code comments may not.
11. `docs/check_style.sh` passes.

## 12. Mechanical checks

`ws/docs/check_style.sh [dir]` (default `src/br_stack`) counts: Python files, space-indented C++ lines, `#pragma once`,
bad/missing header guards, CRLF files, Doxygen markers, non-ASCII characters in code, `launch.py` files, forbidden CMake
flag lines, missing `.cpp` banners, missing package READMEs, comment lines over 90 chars, long /* */ blocks, trailing whitespace. Exit code is non-zero when a hard
check (all except trailing whitespace and long lines) fails.

Formatter: `uncrustify -c docs/uncrustify_br.cfg --replace --no-backup <files>` gives the tab/brace layout. It does not
fix names, comments, guards or banners, and it can mangle long lambdas: always read the diff and fix by hand.
