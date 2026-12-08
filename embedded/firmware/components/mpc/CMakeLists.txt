# Controller shared with the PC (common/ in embedded/), in float: the ESP32 only has a single-precision FPU.
# Own optimisation (the rest of the firmware follows the sdkconfig): MPC_OPT=-O3 in the environment switches it
# (default -O3, 13% faster than -O2 in the bench; run pio run -t clean before switching).
set(COMUM ${CMAKE_CURRENT_LIST_DIR}/../../../common)
idf_component_register(SRCS ${COMUM}/chronos.c ${COMUM}/qlpv_mpc.c ${COMUM}/modelo.c ${COMUM}/estimador.c
                            ${COMUM}/config.c ${COMUM}/controlador.c ${COMUM}/planta.c ${COMUM}/mpc_acados.c
                       INCLUDE_DIRS ${COMUM}
                       REQUIRES acados
                       LDFRAGMENTS linker.lf)   # everything in RAM (linker.lf)
target_compile_definitions(${COMPONENT_LIB} PUBLIC REAL_FLOAT CHRONOS_FIXO)   # FIXO: constant sizes (chronos.c)
# mpc.solver = acados (acados component): the mpc_acados.c bridge talks to acados in double
target_compile_definitions(${COMPONENT_LIB} PRIVATE USA_ACADOS)
set_source_files_properties(${COMUM}/mpc_acados.c PROPERTIES COMPILE_OPTIONS "-Wno-double-promotion;-Wno-error=double-promotion")
set(MPC_OPT "$ENV{MPC_OPT}")
if(NOT MPC_OPT)
    set(MPC_OPT "-O3")
endif()
target_compile_options(${COMPONENT_LIB} PRIVATE ${MPC_OPT} -Werror=double-promotion)
target_compile_definitions(${COMPONENT_LIB} PUBLIC MPC_OPT_STR="${MPC_OPT}")
# timing profile per stage (furuta -bench): always compiled, switched on only during the bench (chronos_relogio != NULL)
target_compile_definitions(${COMPONENT_LIB} PUBLIC CHRONOS_PERFIL)
message(STATUS "controller (mpc component) built with ${MPC_OPT}")
