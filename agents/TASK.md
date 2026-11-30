# Robot Trajectory Editor

## Brief

This is the source code of a web-based robot trajectory editor. It allows users to create, edit, and visualize robot trajectories in a user-friendly interface. The editor supports various robot models and provides tools joint position sequence editing, robot position sequence editiing, and trajectory playback.

## Features

### Loading and Saving Trajectories

- Load the existing robot trajectory file in `.npz` format.

- Save the current trajectory to a `.npz` file for future use.

- Each `.npz` file contains the following data:
  - `framerate`: a np array of Size[] type float32, representing the framerate of the trajectory.
  - `joint_names`: a 1D np array of type string, representing the names of the robot joints. It's ordered according to the joint position sequence.
  - `joint_pos`: a 2D np array of Size[frame_count, joint_count] type float32, representing the joint position sequence of the robot trajectory.
  - `base_pos_w`: a 2D np array of Size[frame_count, 3] type float32, representing the robot base position sequence in world coordinates (in x,y,z order)
  - `base_quat_w`: a 2D np array of Size[frame_count, 4] type float32, representing the robot base orientation sequence in world coordinates (in w,x,y,z order)

### User Interface

- The editor provides a main window with a 3D visualization of the robot and its trajectory, as well as the terrain mesh if loaded.

    - Show the world coordinate axis in the main 3D window, with the origin at (0,0,0) and the z-axis pointing up. Do notice that the terrain mesh must be in the same coordinate system as the robot trajectory.

    - If no terrain mesh loaded, create a flat ground plane at z=0 for the robot to stand on.

    - The view can be rotated, panned, and zoomed using mouse or touch gestures.

- On the left, there is a panel for loading and saving trajectories, as well as selecting the robot model (if the launch CLI does not provide a robot urdf path)

    - A "Load Trajectory" button allows users to load an existing trajectory file in `.npz` format.

        - If multiple files are selected, the editor should load them one by one. Then show the file list below the "Load Trajectory" button, and allow the user to select which trajectory to visualize and edit.

        - If a folder is selected, please select all files ends with `.npz` in the folder, and load them one by one.

        - After loading multiple files, the list box should be drag-able to make the list box larger or smaller, both in wdith and height.

    - A "Load Terrain" button allows users to load a terrain file in `.obj` format. The terrain mesh file has the same coordinate system as the robot trajectory, and the robot will be placed on the terrain when the trajectory is played.

        - Only one terrain mesh can be loaded at a time. If a new terrain mesh is loaded, the previous one will be replaced.

        - Show the terrain file name below the "Load Terrain" button.

    - A "Save Trajectory" button allows users to save the current trajectory to a `.npz` file. (prompt the use to select a file path)

    - A "Edit Terrain" button allows the user to edit the terrain mesh in a pop-up window. The user can crop, down-sample, scale (w.r.t the origin), move, and rotate the terrain mesh. If the window is closed, the terrain mesh will be updated in the main window.

    - A "Save Terrain" button allows users to save the current terrain mesh to a `.obj` file.

    - A "Question Mark" button that opens a pop-up window with instructions on how to use the editor.

- On the left, there is a panel for selecting critical robot state target, such as joint name (for joint position), base position, and base orientation.

- On the left, there is a panel for adjusting the x-y-z coordinate of the entire trajectory, but only about the robot base psition and orientation.

    - The panel is called "Whole Trajectory Transform", and it contains 6 scroll bars for adjusting the "x", "y", "z", "roll", "pitch", and "yaw" of the entire trajectory.

    - When user adjust the scroll bar (as well as the text box) on "x", "y", "z", "roll", "pitch", or "yaw", before clicking the apply, the entire trajectory should be tranformed acordingly. And the user should also see the update in the main 3D window and in the timeline.

    - The operation should be revertable with a single "Ctrl + Z" key press.

- On the left, there is a block below the "Edit Target" block for special operation buttons, such as "Fill", "Smooth", "Play", "Pause".

    - "Fill": Automatically fills the selected `Edit Target` channel with its value at the current frame when clicked. If a segment of the timeline is selected, only that segment of the channel will be filled. If no segment is selected, the entire channel will be filled. All other channels are left unchanged.

    - "Smooth": Removes high-frequency jitter from the selected state trajectory (low-pass filtering) when clicked, while preserving the overall shape of the motion. If a segment of the tlimeline is selected, only that segment will be smoothed. If no segment is selected, the entire trajectory will be smoothed.

    - "Interpolate": Interpolate the selected segment of the trajectory using linear interpolation from the start frame to the end frame. If no segment is selected, no interpolation will be performed.

    - "Cartesian Interpolate": Interpolate the 3D position and orientation of some selected link using linear interpolation from the start frame to the end frame (pre-selected in the timeline). Since the robot state is represented in joint space, this button should pop up a window:
        - Letting the user select what links to interpolate, whether each link constrains position only or both position and orientation, and the interpolation method (linear or cubic).
            - When selecting position-only constraint, the interpolation should be a position (point) relative the that selected link's local frame.
                - It should pop-up a new window letting the user to configure the relative position by showing the reference link and the mesh of the selected link in a new 3D window.
                - The user should be able to drag a x/y/z scroll bar to decide the relative position of the selected link in its local frame.
                - The visualization of the mesh of the selected link should be 0.6 transparent, and the relative position of the selected link should be visualized as a small sphere in the new 3D window.
        - After clicking "apply" in the popup-window, the editor shall compute the floating-base IK for each frame in the selected segment, and update the base pose and joint position sequences accordingly. If the IK fails for any frame, the editor should display a warning message to the user and abort the application of the interpolation, and stay in the current state without any changes.
        - After clicking "cancel" in the popup-window, the editor shall do nothing and stay in the current state without any changes.

    - "Segments": selected segments of the entire trajectory
        - When clicked, the web should pipup a window (with non-editable 3d motion visualization window and a timeline) to let the user select the start frame and end frame of each segment to be selected.
        - The popup window should display the current frame in 3D view, and the user can click "Set Start Frame" or "Set End Frame" to set the start frame and end frame of the segment to be selected.
        - In the popup window, it should add a "Add Segment" button to add more segments to be selected, and a "Remove Segment" button on each line of the selected segments to remove the segment from the selection.
        - When the "Apply" button is clicked, the editor should chop those segments from the entire trajectory, and only keep the selected segments in the trajectory.
            - If resulting in multiple segments, the editor should put them into different trajectory files, and save the files to the same folder as the original trajectory file, with the suffix "_segment_1", "_segment_2", etc. added to the original file name.

    - "Trajectory Optimize": Run model-based optimization of the entire edited trajectory under the available robot and terrain constraints.

        - Add a "Trajectory Optimize" button to this operations block. Clicking it starts optimization of the loaded trajectory using the loaded robot model and terrain (or the default ground plane).
          - It pops up a window (still in the web page), and shows what parameters that the user can tune. For example:
            - "max_effort_scale": that expand the original maximum actuator effort stated in the URDF file.

        - Always optimize across the entire trajectory. Every assigned keyframe is a fixed constraint, regardless of where it occurs; keyframes do not limit the optimization range. If there are no keyframes, all frames may be optimized.
        - Keep the robot configuration at each assigned keyframe exactly equal to its pre-processing value: all joint positions, world-frame base position, and world-frame base orientation. Remove these fixed configuration values from the optimization variables. The configuration at every non-keyframe frame remains eligible for optimization.
        - Preserve frame count, frame rate, joint names, and the existing `.npz` trajectory format. The optimizer may use internal velocities and controls as needed. Treat the existing edited trajectory as the reference to stay close to when multiple feasible solutions exist.
        - Use a model-based constrained optimization method, with direct collocation as the recommended starting approach. Enforce the robot equations of motion, available joint position/velocity and actuator limits, valid base orientation, and non-penetration of the loaded terrain or default ground. The current pipeline has no contact information: do not require contact labels or add contact-force or friction constraints. The solver must honor the fixed time between frames and must not relax keyframe constraints.
        - Check the resulting trajectory against the enforced model and non-penetration constraints, including behavior between optimization nodes rather than only at keyframes. Report success only when the result meets stated numerical tolerances; display the residual or violated constraint when it does not.
        - If the required model data are missing, the fixed keyframes are infeasible under the enforced constraints, the solver fails, or validation fails, show a clear diagnostic and leave the original trajectory unchanged. On success, apply the result as one undoable edit and update the timeline, robot state panel, and 3D view.
        - If the optimization process failed, show a preview of the optimized motion trajectory and give user two options: keep or dump.
        - Direct collocation background: [MIT Underactuated Robotics, Trajectory Optimization](https://underactuated.mit.edu/trajopt.html).

- On the bottom, there should be a drag-and-drop timeline for editing the joint position sequence and robot position sequence when selected. Users can add, remove, and modify keyframes in the timeline.

    - Double-clicking the timeline adds a keyframe anchor at the clicked frame.

    - Dragging a keyframe anchor draws the selected `Edit Target` plot on the timeline:

        - horizontal movement changes the frame, vertical movement changes the value, and values are drawn continuously across crossed frames.

        - The frame cursor and the entire 3D visualizer scene should follow the dragged anchor.

        - The timeline drawing function should be touch-screen friendly. If the user is on iPad with pen, the user should be able to drag the anchor with the pen, and the timeline should follow the pen movement.

    - The timeline should support zooming in and out.

        - Always display the current frame range and value range on the zommed timeline, and allow the user to adjust the frame range and value range by dragging the edges of the global timeline.

        - For PC users, the user can use "Alt + mouse wheel" to zoom in and out of the timeline.

        - For iPad users, the user can use "two-finger pinch" on the timeline panel to zoom in and out of the timeline.

    - Right-clicking a keyframe anchor removes it.

    - Smoothing preserves the exact values of keyframe anchors.

- Using "Shift" + mouse-drag to select a segment of the timeline. The selected segment will be highlighted in the timeline.

    - If a timeline segment is selected, "Up" or "Down" arrow key will move the value of the selected target up or down by a small step for all frames in the selected segment.

- On the right, there is a panel for displaying the current robot state, including joint positions, base position, and base orientation. Users can also manually input values to update the robot state.

    - All three section should have a name, a scroll bar, and a text box for the exact value, for each aspect of the state. The scroll bar and text box should be synchronized, and changing one should update the other.

    - If no trajectory file is loaded, it should also display the current robot state value (base pose and joint positions) that matches the 3D scene in realtime.

    - By draging the scroll bar, the user can change the value of the selected target in the current frame. The text box should also be updated accordingly.

    - The size for the text value box and the state name should have enough space to display the entire name and value, and the user should be able to copy the value from the text box.

- In the main 3D window, where the user can click and drag the robot to change its current position and orientation.

    - All cooresponding state (either joint position or base position/orientation) will be updated in the timeline and the robot state panel.

    - "Single-click" on the robot body will select the link to be moved.

        - A 6Dof gizmo will be displayed on the selected link, allowing the user to move and rotate the link in 3D space.

        - Another single-click on the same robot body will deselect the link and hide the gizmo.

    - If the robot double-clicked any body link, the editor should make that link fixed in the world coordinate system, and the user can drag the robot to change its base position and orientation. The joint positions will be updated accordingly.

        - An alert message should be displayed on the top of the main window to inform the user that the link is fixed in the world coordinate system.

        - The mesh of the fixed link should be highlighted in the main 3D window.

        - The user can double-click the fixed link again to unfix it, and the editing mode will return to the default mode where the robot body can be dragged to change its joint positions.

        - Allowing multiple links to be fixed in the world coordinate system is required functionality. The user can double-click any link to fix it, and double-click the same link again to unfix it.

- When the `Edit Target` is selected. The user pressing "Up" or "Down" arrow key shall move the value of the selected target up or down by a small step. The step size can be adjusted in the launch terminal.

- No matter whether the `Edit Target` is selected. As long as the motion is loaded, the user pressing "Left" or "Right" arrow key shall move the value of the selected target left or right by a small step. The step size can be adjusted in the launch terminal.

### Keyboard Shortcuts

- When the user press "Space" key, the trajectory playback will be toggled between play and pause.

- When the user press "Ctrl + Z" key, the last operation will be undone.

    - When the user keep pressing "Ctrl + Z" key, the previous operations will be undone one by one continusly.

- When the user press "Ctrl + S" key, pop up the windows to save the trajectory file.

- When the user press "I" key, or "O" key, the current cursor frame shall be selected as the start frame or end frame of the timeline segment, respectively. Pressing "U" key will unselect the timeline segment.

    - When only "I" or "O" key is pressed, the timeline segment will be selected from the start frame to the end of the timeline, or from the start of the timeline to the end frame, respectively.

- When the user press "," or "." key, the "Edit Target" will be moved to the previous or next target, respectively.

    - But do Not move across "Joint", "Base Position", and "Base Orientation" blocks. For example, if the current target is the last joint, pressing "." key will move the target to the first joint, but not to the base position.

### Implementation Requirements

- The robot state must be stored as a dedicated class, which contains the joint position sequence, base position sequence, and base orientation sequence. The class should provide methods for loading and saving the state to a `.npz` file, as well as methods for updating the state based on user input.

- The editor should be implemented using a web framework (e.g., React, Vue.js) for the frontend and a backend server (e.g., Flask, Django) to handle file loading and saving.

- Please use common libraries for 3D visualization (e.g., Three.js, Babylon.js) to render the robot and terrain in the main window.

- The package is installable via `pip install -e .` (exposing `python -m robot_trajectory_editor.launch` and the `robot-trajectory-editor` CLI command) so it can be launched from any working directory (e.g. `conda run -n <env> --no-capture-output python -m robot_trajectory_editor.launch ...`). By default, Flask serves the built frontend (`robot_trajectory_editor/frontend/dist/`) on a single port (`--port`, default `5000`); passing `--dev` runs the Vite dev server alongside Flask. Pass `--file-explorer-side {client,server}` (default `client`) to choose whether Load/Save file dialogs open the client browser file picker or an in-page file explorer browsing the server filesystem.

  - When `--file-explorer-side server`, the in-page file explorer should also accept a direct file path to open the file, apart from navigating to the correct folder in the navigation text box.

- If the CLI launch command provides a robot urdf path (via `--robot-urdf` or `--robot_urdf_path`), the urdf path could be as follows:

```
python -m robot_trajectory_editor.launch --robot-urdf /path/to/robot.urdf
```

which means the path is a local file path, or

```
python -m robot_trajectory_editor.launch --robot-urdf package://robot_description/urdf/robot.urdf
```

which means the path is a python package path, where `robot_description` is the name of the package, and `urdf/robot.urdf` is the relative path to the urdf file in the package. (`--robot_urdf_path` is accepted as an alias for `--robot-urdf`.)
