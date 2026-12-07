# Watch button inspection: recipe (measuring points), the homing and measuring sequence, its task
# on core 0 and the console command `insp`. inspect_recipe.c and inspect_seq.c are portable C and
# are also built on the PC by firmware/test/run_test.py.

idf_component_register(
    SRCS "inspect_recipe.c" "inspect_seq.c" "inspect.c" "inspect_console.c" "inspect_log.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_common
    PRIV_REQUIRES ecat machine console esp_timer freertos log
)
