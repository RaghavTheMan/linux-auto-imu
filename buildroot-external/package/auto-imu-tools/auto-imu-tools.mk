################################################################################
#
# auto-imu-tools
#
################################################################################

AUTO_IMU_TOOLS_VERSION = 1.0.0
AUTO_IMU_TOOLS_SITE = $(BR2_EXTERNAL_AUTO_IMU_PATH)/../userspace
AUTO_IMU_TOOLS_SITE_METHOD = local
AUTO_IMU_TOOLS_LICENSE = GPL-2.0

AUTO_IMU_TOOLS_CONF_OPTS = \
	-DAUTO_IMU_UAPI_INCLUDE_DIR=$(BR2_EXTERNAL_AUTO_IMU_PATH)/../include/uapi \
	-DAUTO_IMU_BUILD_TESTS=OFF \
	-DAUTO_IMU_ENABLE_SANITIZERS=OFF

$(eval $(cmake-package))
