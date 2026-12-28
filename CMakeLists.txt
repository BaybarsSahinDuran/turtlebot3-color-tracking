cmake_minimum_required(VERSION 3.0.2)
project(turtlebot3_color_tracking)

find_package(catkin REQUIRED)

catkin_package()

catkin_install_python(PROGRAMS
  script/color_tracking.py
  script/eskenar_ucgen.py
  script/lazer_verisi.py
  script/nesne_tanima_agirlik_merkezi_bulma.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch worlds
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
