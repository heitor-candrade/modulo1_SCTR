idf_component_register(
    SRCS
        "main.c"
        "acquisition.c"
        "mcp3208.c"
        "rms_window.c"
        "prot_fsm.c"
        "sys_fsm.c"
        "supervisor.c"
        "network.c"
        "tx_policy.c"
        "w5500.c"
        "packet.c"
        "params.c"
        "params_store.c"
        "mini_json.c"
        "shared.c"
    INCLUDE_DIRS "."
    REQUIRES
        driver
        esp_timer
        nvs_flash
        esp_system
)

target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Wno-unused-parameter)
