# Current local team-interface integration — 2026-11-13

Use [CONTINUATION_20261113.md](CONTINUATION_20261113.md) for current evidence and run instructions. The previous 78-test document is preserved in references/historical-20261111/TEAM_ARUCO_INTEGRATION.md; it describes an older upstream detector.

The new pinned interfaces are in references/upstream-20261113/MANIFEST.json. Current synthetic-interface results are under evidence/review_20261113/team_interfaces/ and current_docking.json. The updated detector no longer reports pickup on first marker detection. On this OpenCV 4.6 host the validation adapter uses DetectorParameters_create; this is an explicit runtime compatibility change, not an unmodified cross-platform execution claim.

The real upstream docking wrapper calls /mdp/follower/set_control=false before taking velocity ownership. It remains disabled until /docking/set_enabled=true; a successful service response can mean activation is pending. It consumes guarded /localisation/odometry/filtered in docking_odom and /localisation/fusion_status. That private pose must not replace global navigation odometry or a map goal. Observe /docking/status, disable docking before explicit follower reacquisition and publish a new goal for the new NAVIGATE stage.

Tests used synthetic timestamped inputs and actual generated ROS messages/DDS/services. They did not run Gazebo, a real EKF, physical insertion or pickup. The current task manager has no transport/place stages or automatic docking-enable call. Full task integration remains pending.

The optional team_interfaces launch includes docking_abort: TIMEOUT/IDLE/DONE requests /docking/set_enabled=false, without velocity publications. Start the bridge before the current volatile, state-change-only task publisher. Unavailable or pending disable responses are explicitly unconfirmed; no hard real-time or global-mux guarantee is claimed. The synthetic DDS test now includes the real docking wrapper receiving task TIMEOUT through this local bridge.
