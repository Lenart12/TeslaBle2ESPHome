file(GLOB SRCS go/*.cpp internal/*/*.cpp pkg/*/*.cpp pkg/connector/ble/*.cpp
     pkg/protocol/protobuf/*.cpp pkg/protocol/protobuf/*.c pkg/protocol/protobuf/google/protobuf/*.c nanopb/*.c)
idf_component_register(SRCS ${SRCS} INCLUDE_DIRS . nanopb pkg/protocol/protobuf REQUIRES mbedtls)
target_compile_definitions(${COMPONENT_LIB} PUBLIC PB_ENABLE_MALLOC=1 PB_VALIDATE_UTF8=1)
