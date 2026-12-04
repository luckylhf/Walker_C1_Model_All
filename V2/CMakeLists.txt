cmake_minimum_required(VERSION 3.10)
project(walker_c1_description)
find_package(ament_cmake REQUIRED)
install(DIRECTORY urdf meshes launch config mujoco usd 关键参数 tests
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN ".DS_Store" EXCLUDE)
install(DIRECTORY neck_sleeve_preview
  DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS
  PATTERN "__pycache__" EXCLUDE
  PATTERN ".DS_Store" EXCLUDE)
install(FILES script/build_models.py script/dh116s.py script/package_manifest.py script/view_mujoco.py
  script/check_dh116s_sweeps.py
  script/urdf2usd.py script/model_inertials.py
  script/foot_collisions.py script/augment_sensors.py
  DESTINATION share/${PROJECT_NAME}/script)
install(FILES "docs/1、URDF-C1.png" "docs/2、Mujoco-C1.png" "docs/3、USD-C1.png"
  "docs/4、C1左脚_胶囊碰撞_示意图.png"
  DESTINATION share/${PROJECT_NAME}/docs)
install(FILES docs/source/body_v2.urdf.xml
  docs/source/left_hand.urdf.xml docs/source/dh116s_hands.urdf.xml
  docs/source/right_hand.urdf.xml docs/source/dummy_hands.urdf.xml
  DESTINATION share/${PROJECT_NAME}/docs/source)
install(FILES README.md NOTICE.md LICENSE DESTINATION share/${PROJECT_NAME})
ament_package()
