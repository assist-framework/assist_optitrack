<p>This page is generated automatically.</p><p>Here you can find all the components listed in the factory for the plugin <strong>assist_optitrack</strong>.</p>

 + \ref ComponentassistoptitrackConnectToOptiTrack


\defgroup Component Component


\defgroup Componentassist assist
\ingroup Component


\defgroup Componentassistoptitrack assist::optitrack
\ingroup Componentassist


\defgroup ComponentassistoptitrackConnectToOptiTrack ConnectToOptiTrack
\ingroup Componentassistoptitrack
<h2>Description:</h2>
<p>ConnectToOptiTrack</p>
<hr/>
<details open>
<summary><strong><h3>Parameters & Links</h3></strong></summary>
<div style='margin-left: 1em'>
<h3>Parameters:</h3><ul><li><strong>name</strong> (<em>assist::core::BaseNode::NodeNameParam</em>): Name of the component</li><li><strong>printLog</strong> (<em>bool</em>): Print the log of the component on terminal</li><li><strong>multicastAddress</strong> (<em>std::__cxx11::basic_string<char, std::char_traits<char>, std::allocator<char> ></em>): MulticastAddress</li><li><strong>dataPort</strong> (<em>int</em>): DataPort</li><li><strong>scale</strong> (<em>double</em>): scale markers</li></ul><h3>Input Links:</h3><ul></ul><h3>Output Links:</h3><ul><li><strong>trackedMarkers</strong>: Output: Tracked Markers sent via Motive</li><li><strong>markersComposingRigid</strong>: Output: Point which compose the rigid bodys</li><li><strong>trackedRigidMarkers</strong>: Output: Tracked Rigid body Markers sent via Motive</li></ul><h3>InOutput Links:</h3><ul></ul><h2>Data List Input:</h2><ul></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Tasks</strong></summary>
<div style='margin-left: 1em'>
<ul><li> <strong></strong>: ConnectToOptiTrack<ul><li><strong>Input:</strong><ul><li><em>TaskInput_OnAnySignal</em>: {<strong>Input signal executing on OnAnySignal</strong>}</li></ul></li></ul></li></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Python Binding</strong></summary>
<p><strong>Attributes</strong></p>
<ul>
<li><b>trackedMarkers</b> : Output: Tracked Markers sent via Motive</li>
<li><b>markersComposingRigid</b> : Output: Point which compose the rigid bodys</li>
<li><b>trackedRigidMarkers</b> : Output: Tracked Rigid body Markers sent via Motive</li>
<li><b>name</b> : Name of the component</li>
<li><b>printLog</b> : Print the log of the component on terminal</li>
<li><b>multicastAddress</b> : MulticastAddress</li>
<li><b>dataPort</b> : DataPort</li>
<li><b>scale</b> : scale markers</li>
</ul>
<p><strong>Methods</strong></p>
<ul>
<li><b>get_inoutput(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an inoutput link</li>
<li><b>get_input(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an input link</li>
<li><b>get_output(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an output link</li>
<li><b>get_param(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get  a pointer to a parameter of the task</li>
<li><b>print_tasks(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an output link</li>
</ul>
</details>


