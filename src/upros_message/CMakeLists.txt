cmake_minimum_required(VERSION 3.0.2)
project(upros_message)

find_package(catkin REQUIRED COMPONENTS
  message_generation
)

add_message_files(
  FILES
    SingleServo.msg
    MultipleServo.msg
)

add_service_files(
  FILES
    ArmPosition.srv
    ClawPosition.srv
    ServoPosition.srv
)

generate_messages()

catkin_package(
  CATKIN_DEPENDS message_runtime
)
