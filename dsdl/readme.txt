The thiemar DSDL types (thiemar.equipment.esc.Status, default data type ID 20034, set by the
id_ext_status parameter). tools/gen_dronecan.sh compiles them, with the standard uavcan types,
into app/dronecan/ with sfwa-dronecan:

    tools/gen_dronecan.sh [SFWA_DRONECAN_DIR] [UPSTREAM_DSDL_DIR]
