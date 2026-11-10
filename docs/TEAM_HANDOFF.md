# Group 17 | Week 7 handoff

Ruijun maintains the Ubuntu reference workspace and accepts modules for integration. Share source, launch files, configuration, dependencies and reproducible test evidence. The distribution ZIP can be used until the shared repository link is available.

| Owner | First runnable delivery |
|---|---|
| Sushma | Localisation and SLAM launch/config files, a test map with metadata, TF publisher ownership and evidence of mapping and localisation. |
| Imisioluwa | ArUco pose in the fork frame, detection-valid/lost output and first runnable visual alignment controller. Use the supplied marker specification. |
| Keran | MDP tests for an open grid, obstacle detour and unreachable goal, map/start/goal conventions, ROS map/pose inputs, path output and path following. The submitted code is awaiting review. |
| Ploysirin | Mission state machine, lift connection, timeout/retry/failure behaviour and transition tests. Label any mocked navigation, docking or pickup inputs. |
| Ruijun | Shared simulation and setup, interface coordination, debugging support and integration on the Ubuntu reference machine. |

The Monday 9 November progress check is at 16:00 UK time. The first runnable handoff is at 20:00 UK time. Report what runs, what has been tested, what remains, and the precise error or interface you need help with. Send the current module and evidence even if some features remain blocked.

Each module submission should include exact build and launch commands, inputs and outputs, topic types, frames and units, plus one normal test and one relevant failure test. Distinguish simulated or mocked inputs from live module outputs. Report the version or commit you tested.

The Week 7 milestone is a complete unobstructed A-to-B mission. Week 8 adds full obstacle and failure handling before feature freeze. Comparative experiments and evaluation follow in Week 9.
