# Watch button inspection: recipe (measuring points), the homing and measuring sequence, its task
# on core 0 and the console command `insp`. inspect_recipe.c, inspect_seq.c and
# inspect_guard.c is portable C and is also built on the PC by firmware/test/run_test.py.

idf_component_register(
    SRCS "inspect_recipe.c" "inspect_seq.c" "inspect_guard.c" "inspect.c" "inspect_console.c" "inspect_log.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_common
    PRIV_REQUIRES ecat machine console esp_timer freertos log
)
