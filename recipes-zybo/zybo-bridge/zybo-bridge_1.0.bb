SUMMARY = "Zybo UDP<->Serial bridge (Boost.Asio)"
DESCRIPTION = "Bridges UDP commands to UART serial port on Zybo/Zynq board"
LICENSE = "MIT"
LIC_FILES_CHKSUM = "file://${COMMON_LICENSE_DIR}/MIT;md5=0835ade698e0bcf8506ecda2f7b4f302"

SRC_URI = "file://zybo_bridge.cpp"
S = "${WORKDIR}"

DEPENDS = "boost"

CXXFLAGS += "-std=c++17 -Wall -O2"
LDFLAGS  += "-lboost_system -lpthread"

do_compile() {
    ${CXX} ${CXXFLAGS} ${LDFLAGS} \
        ${WORKDIR}/zybo_bridge.cpp \
        -o ${WORKDIR}/zybo-bridge
}

do_install() {
    install -d ${D}${sbindir}
    install -m 0755 ${WORKDIR}/zybo-bridge ${D}${sbindir}/zybo-bridge
}

FILES:${PN} = "${sbindir}/zybo-bridge"
