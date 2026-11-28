/** Small URDF used by the parser tests. */
export const TEST_URDF = `<?xml version="1.0"?>
<!-- test arm -->
<robot name="test arm">
  <link name="world"/>
  <link name="base">
    <visual><origin xyz="0 0 0.05"/><geometry><cylinder radius="0.1" length="0.1"/></geometry></visual>
    <collision><origin xyz="0 0 0.05"/><geometry><cylinder radius="0.1" length="0.1"/></geometry></collision>
  </link>
  <link name="upper">
    <visual><origin xyz="0 0 0.2" rpy="0 0 0"/><geometry><box size="0.1 0.1 0.4"/></geometry></visual>
  </link>
  <link name="fore">
    <visual><geometry><mesh filename="package://x/fore.stl"/></geometry></visual>
  </link>
  <link name="slider"><visual><geometry><sphere radius="0.03"/></geometry></visual></link>
  <link name="tool0"/>
  <link name="camera"/>
  <joint name="world_fixed" type="fixed">
    <parent link="world"/><child link="base"/><origin xyz="0 0 0.1"/>
  </joint>
  <joint name="j_yaw" type="continuous">
    <parent link="base"/><child link="upper"/>
    <origin xyz="0 0 0.1" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit velocity="1.5" effort="10"/>
  </joint>
  <joint name="j_pitch" type="revolute">
    <parent link="upper"/><child link="fore"/>
    <origin xyz="0 0 0.4" rpy="1.5707963267948966 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-2" upper="2" velocity="2" effort="10"/>
  </joint>
  <joint name="j_slide" type="prismatic">
    <parent link="fore"/><child link="slider"/>
    <origin xyz="0.3 0 0"/><axis xyz="1 0 0"/>
    <limit lower="0" upper="0.2" velocity="0.25" effort="10"/>
  </joint>
  <joint name="tool_fixed" type="fixed">
    <parent link="slider"/><child link="tool0"/><origin xyz="0.05 0 0"/>
  </joint>
  <joint name="camera_fixed" type="fixed">
    <parent link="upper"/><child link="camera"/><origin xyz="0 0.1 0"/>
  </joint>
</robot>`;
