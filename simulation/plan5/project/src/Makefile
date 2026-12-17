#******************************************************************************
#*  CarMaker - Version 15.1
#*  Virtual Test Driving
#*
#*  Copyright ©1998-2026 IPG Automotive GmbH. All rights reserved.
#*  www.ipg-automotive.com
#******************************************************************************
#**
#**  Application Makefile
#**  Run with 'make V=1 ...' for a verbose build.
#**
#******************************************************************************

include /opt/ipg/carmaker/linux64-15.1/include/MakeDefs.linux64

# ROS2 bridge configuration.
ROS2_DISTRO =		humble
ROS2_ROOT =		/opt/ros/$(ROS2_DISTRO)
ROS2_INCLUDE =		$(ROS2_ROOT)/include
ROS2_LIB =		$(ROS2_ROOT)/lib
AUTORACER_VENDOR_INSTALL ?=	/opt/ipg/carmaker/linux64-15.1/autoracer_hooke/vendor_ws/install
AUTOWARE_CONTROL_PATH =	$(AUTORACER_VENDOR_INSTALL)/autoware_control_msgs
AUTOWARE_PLANNING_PATH =	$(AUTORACER_VENDOR_INSTALL)/autoware_planning_msgs
AUTOWARE_VEHICLE_PATH =	$(AUTORACER_VENDOR_INSTALL)/autoware_vehicle_msgs
AUTOWARE_SENSING_PATH =	$(AUTORACER_VENDOR_INSTALL)/autoware_sensing_msgs
AUTOWARE_ADAPI_PATH =	$(AUTORACER_VENDOR_INSTALL)/autoware_adapi_v1_msgs
FIXPOSITION_MSGS_PATH =	$(AUTORACER_VENDOR_INSTALL)/fixposition_driver_msgs
TIER4_VEHICLE_PATH =	$(AUTORACER_VENDOR_INSTALL)/tier4_vehicle_msgs

CC =			/usr/bin/gcc
CXX =			/usr/bin/g++
CXXFLAGS +=		-std=c++17

PREINC_CFLAGS +=	-I$(AUTOWARE_CONTROL_PATH)/include/autoware_control_msgs \
				-I$(AUTOWARE_PLANNING_PATH)/include/autoware_planning_msgs \
				-I$(AUTOWARE_VEHICLE_PATH)/include/autoware_vehicle_msgs \
				-I$(AUTOWARE_SENSING_PATH)/include/autoware_sensing_msgs \
				-I$(AUTOWARE_ADAPI_PATH)/include/autoware_adapi_v1_msgs \
				-I$(FIXPOSITION_MSGS_PATH)/include/fixposition_driver_msgs \
				-I$(TIER4_VEHICLE_PATH)/include/tier4_vehicle_msgs \
			-I$(ROS2_INCLUDE)/rclcpp \
			-I$(ROS2_INCLUDE)/rcl \
			-I$(ROS2_INCLUDE)/rmw \
			-I$(ROS2_INCLUDE)/rcutils \
			-I$(ROS2_INCLUDE)/rcpputils \
			-I$(ROS2_INCLUDE)/geometry_msgs \
			-I$(ROS2_INCLUDE)/nav_msgs \
			-I$(ROS2_INCLUDE)/std_msgs \
			-I$(ROS2_INCLUDE)/builtin_interfaces \
			-I$(ROS2_INCLUDE)/rosidl_runtime_c \
			-I$(ROS2_INCLUDE)/rosidl_runtime_cpp \
			-I$(ROS2_INCLUDE)/rosidl_typesupport_cpp \
			-I$(ROS2_INCLUDE)/rosidl_typesupport_interface \
			-I$(ROS2_INCLUDE)/rosidl_typesupport_introspection_cpp \
			-I$(ROS2_INCLUDE)/rcl_interfaces \
			-I$(ROS2_INCLUDE)/rcl_yaml_param_parser \
			-I$(ROS2_INCLUDE)/libstatistics_collector \
			-I$(ROS2_INCLUDE)/statistics_msgs \
			-I$(ROS2_INCLUDE)/tracetools \
			-I$(ROS2_INCLUDE)/tf2 \
			-I$(ROS2_INCLUDE)/tf2_ros \
			-I$(ROS2_INCLUDE)/tf2_geometry_msgs \
			-I$(ROS2_INCLUDE)/sensor_msgs \
			-I$(ROS2_INCLUDE)/action_msgs \
			-I$(ROS2_INCLUDE)/unique_identifier_msgs \
			-I$(ROS2_INCLUDE)/rosgraph_msgs

LDFLAGS +=		-L$(AUTOWARE_CONTROL_PATH)/lib \
				-L$(AUTOWARE_PLANNING_PATH)/lib \
				-L$(AUTOWARE_VEHICLE_PATH)/lib \
				-L$(AUTOWARE_SENSING_PATH)/lib \
				-L$(AUTOWARE_ADAPI_PATH)/lib \
				-L$(FIXPOSITION_MSGS_PATH)/lib \
					-L$(TIER4_VEHICLE_PATH)/lib \
				-L$(ROS2_LIB) \
			-Wl,--no-as-needed \
				-Wl,-rpath,$(AUTOWARE_CONTROL_PATH)/lib \
				-Wl,-rpath,$(AUTOWARE_PLANNING_PATH)/lib \
				-Wl,-rpath,$(AUTOWARE_VEHICLE_PATH)/lib \
				-Wl,-rpath,$(AUTOWARE_SENSING_PATH)/lib \
				-Wl,-rpath,$(AUTOWARE_ADAPI_PATH)/lib \
				-Wl,-rpath,$(FIXPOSITION_MSGS_PATH)/lib \
					-Wl,-rpath,$(TIER4_VEHICLE_PATH)/lib \
				-Wl,-rpath,$(ROS2_LIB)

ROS2_LIBS =		-lrclcpp \
			-lnav_msgs__rosidl_typesupport_cpp \
			-lgeometry_msgs__rosidl_typesupport_cpp \
			-lsensor_msgs__rosidl_typesupport_cpp \
				-lautoware_sensing_msgs__rosidl_typesupport_cpp \
				-lautoware_adapi_v1_msgs__rosidl_typesupport_cpp \
					-lautoware_control_msgs__rosidl_typesupport_cpp \
					-lautoware_planning_msgs__rosidl_typesupport_cpp \
			-lautoware_vehicle_msgs__rosidl_typesupport_cpp \
			-ltier4_vehicle_msgs__rosidl_typesupport_cpp \
				-lfixposition_driver_msgs__rosidl_typesupport_cpp \
			-lGeographic \
			-lstd_msgs__rosidl_typesupport_cpp \
			-lrcl -lrmw -lrcutils -lrcpputils \
			-lrcl_action \
			-lrcl_yaml_param_parser \
			-lrosidl_typesupport_cpp \
			-lrosidl_typesupport_c \
			-lrosidl_runtime_c \
			-lrcl_interfaces__rosidl_typesupport_cpp \
			-lrcl_interfaces__rosidl_typesupport_c \
			-lrcl_interfaces__rosidl_generator_c \
			-laction_msgs__rosidl_typesupport_cpp \
			-laction_msgs__rosidl_generator_c \
			-lgeometry_msgs__rosidl_generator_c \
			-lstd_msgs__rosidl_generator_c \
			-lunique_identifier_msgs__rosidl_generator_c \
			-lbuiltin_interfaces__rosidl_generator_c \
			-lrosgraph_msgs__rosidl_typesupport_cpp \
			-lstatistics_msgs__rosidl_typesupport_cpp \
			-llibstatistics_collector \
			-lrclcpp_action \
			-lament_index_cpp \
			-lrcl_logging_interface \
			-lrcl_logging_spdlog \
			-ltracetools \
			-lrmw_implementation \
			-ltf2_msgs__rosidl_typesupport_cpp \
			-ltf2 -ltf2_ros

APP_VER =		"Car_Generic <insert.your.version.no>"
APP_NAME =		CarMaker.$(ARCH)$(EXE_EXT)

#OPT_CFLAGS =		-g -O1

LD_LIBS =		$(CAR_LIB) \
			$(CARMAKER_LIB) $(DRIVER_LIB) $(ROAD_LIB) $(TIRE_LIB) $(MIO_LIB)
OBJS =			CM_Main.o CM_Vehicle.o User.o IO.o ROS2Bridge.o TM99GnssProfile.o

# Prepend local include/library directory to include path:
# PREINC_CFLAGS +=		-I../include -I../lib/$(ARCH) -I../lib

# Append local include/library directory to include path:
# INC_CFLAGS +=		-I../include -I../lib/$(ARCH) -I../lib


### Linking with RTW-built Simulink models

#MATSUPP_MATVER =	R2022b
#LD_LIBS +=		$(MATSUPP_LIB)


# @@PLUGIN-BEGIN-LIBS@@ - Automatically generated code - don't edit!
# @@PLUGIN-END@@

### END (Linking with RTW-built Simulink models)


default:	$(APP_NAME)
$(APP_NAME):	$(OBJS_$(ARCH)) $(OBJS) $(LD_LIBS_MK) app_tmp.o
	$(QECHO) " LD     $@"
	$Q $(CXX) $(CXXFLAGS) $(LDFLAGS) -o $@ \
		$(OBJS_$(ARCH)) $(OBJS) $(LD_LIBS) $(ROS2_LIBS) $(LDXX_LIBS_OS) \
		app_tmp.o
	$(SET_EXE_PERMISSIONS) $@


install: $(APP_NAME) $(MINGW_DLLS)
	$(INSTALL_APP) $(APP_NAME) $(ARCH)

clean:
	-rm -f 	*~ *% *.o core

app_tmp.cpp: Makefile $(OBJS_$(ARCH)) $(OBJS) $(LD_LIBS_MK)
	$(QECHO) " MK     $@"
	$Q $(CREATE_INFO_CMD)


depend .depend: Makefile
	$(QECHO) " MK     $@"
	@echo -n "" >.depend
ifneq ($(wildcard *.c),)
	$Q-$(CC)  $(CFLAGS)   $(DEPCFLAGS)   *.c   >>.depend 2>/dev/null
endif
ifneq ($(wildcard *.cpp),)
	$Q-$(CXX) $(CXXFLAGS) $(DEPCXXFLAGS) *.cpp >>.depend 2>/dev/null
endif
include .depend
