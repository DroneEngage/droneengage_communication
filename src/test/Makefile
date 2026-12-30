# Makefile for de_comm standalone tests (no de_comm objects, pure logic only)

CXX = g++
CXXFLAGS = -std=c++17 -Wall -Wextra -O2 -g
# -MMD -MP: every .o also records the headers it includes (.d files), so
# changing a header (e.g. a class layout) rebuilds the objects that use it
# instead of linking stale ones (that crashes at run time).
CXXFLAGS += -MMD -MP
INCLUDES = -I..
SRCDIR = ..
TESTDIR = .

# Source files
SV_SOURCES = $(SRCDIR)/de_mission_supervisor/sv_package_model.cpp \
             $(SRCDIR)/de_mission_supervisor/sv_evidence.cpp \
             $(SRCDIR)/de_mission_supervisor/sv_core.cpp
SV_PKG_SOURCES = $(SRCDIR)/de_mission_supervisor/sv_package_model.cpp \
                 $(SRCDIR)/de_mission_supervisor/sv_package_io.cpp \
                 $(SRCDIR)/de_mission_supervisor/sv_action_bridge.cpp
CAP_SOURCES = $(SRCDIR)/de_broker/de_capability_registry.cpp \
              $(SRCDIR)/de_common/de_databus/cap_schema.cpp
SV_DISPATCH_SOURCES = $(SRCDIR)/de_mission_supervisor/sv_action_dispatch.cpp \
                      $(SRCDIR)/de_mission_supervisor/sv_action_bridge.cpp
SV_SENSOR_SOURCES = $(SRCDIR)/de_mission_supervisor/sv_sensor_lane.cpp \
                    $(SRCDIR)/de_mission_supervisor/sv_evidence.cpp \
                    $(SRCDIR)/de_mission_supervisor/sv_package_model.cpp
EVIDENCE_SOURCES = $(SRCDIR)/de_mission_supervisor/sv_evidence.cpp
EV_BUS_SOURCES = $(SRCDIR)/de_mission_supervisor/bus/ev_envelope.cpp \
                 $(SRCDIR)/de_mission_supervisor/bus/ev_dedupe.cpp \
                 $(SRCDIR)/de_mission_supervisor/bus/ev_delivery.cpp \
                 $(SRCDIR)/de_mission_supervisor/bus/ev_ack.cpp \
                 $(SRCDIR)/de_mission_supervisor/bus/ev_cover.cpp \
                 $(SRCDIR)/de_mission_supervisor/bus/ev_facts.cpp \
                 $(SRCDIR)/de_mission_supervisor/bus/ev_bus.cpp
EV_FLEET_SOURCES = $(SRCDIR)/de_mission_supervisor/bus/ev_clock.cpp \
                   $(SRCDIR)/de_mission_supervisor/bus/ev_roster.cpp
GEO_PROJ_SOURCES = $(SRCDIR)/de_geo/de_geo_projector.cpp \
                   $(SRCDIR)/de_common/helpers/helpers.cpp
PERM_SOURCES = $(SRCDIR)/comm_server/andruav_permission_map.cpp \
               $(SRCDIR)/comm_server/andruav_unit.cpp \
               $(SRCDIR)/de_common/helpers/helpers.cpp
WM_CORE_SOURCES = $(SRCDIR)/de_mission_supervisor/world/wm_core.cpp \
                  $(SRCDIR)/de_mission_supervisor/world/wm_model.cpp
EXPR_SOURCES = $(SRCDIR)/de_mission_supervisor/expr/de_expr.cpp \
               $(SRCDIR)/de_mission_supervisor/expr/de_expr_geo.cpp
GEO_SOURCES = $(SRCDIR)/de_mission_supervisor/geo/geo_core.cpp \
              $(SRCDIR)/de_mission_supervisor/geo/geo_generators.cpp
# P4B-04: the instantiation pipeline pulls in expr + geo + the package
# hash helper (sv_package_io -> -lcrypto) wherever it links
INST_SOURCES = $(SRCDIR)/de_mission_supervisor/inst/de_inst.cpp
SV_CORE_TEST_SOURCES = test_sv_core.cpp
SV_PATTERNS_TEST_SOURCES = test_sv_patterns.cpp
SV_PKG_TEST_SOURCES = test_sv_package.cpp
CAP_TEST_SOURCES = test_cap_registry.cpp
SV_DISPATCH_TEST_SOURCES = test_sv_dispatch.cpp
SV_SENSOR_TEST_SOURCES = test_sv_sensor_lane.cpp
EV_BUS_TEST_SOURCES = test_ev_bus.cpp
EV_FACTS_TEST_SOURCES = test_ev_facts.cpp
EV_FLEET_TEST_SOURCES = test_ev_fleet.cpp
GEO_PROJ_TEST_SOURCES = test_static_geo_projection.cpp
PERM_TEST_SOURCES = test_permission_map.cpp
WM_CORE_TEST_SOURCES = test_wm_core.cpp
EVIDENCE_TEST_SOURCES = test_sv_evidence.cpp
EXPR_TEST_SOURCES = test_expr.cpp
GEO_TEST_SOURCES = test_geo.cpp
INST_TEST_SOURCES = test_de_inst.cpp
ALLOC_SOURCES = $(SRCDIR)/de_mission_supervisor/alloc/alloc_assign.cpp \
                $(SRCDIR)/de_mission_supervisor/alloc/sv_alloc.cpp
ALLOC_TEST_SOURCES = test_alloc.cpp
TKO_SOURCES = $(SRCDIR)/de_mission_supervisor/alloc/alloc_progress.cpp \
              $(SRCDIR)/de_mission_supervisor/alloc/sv_takeover.cpp
TKO_TEST_SOURCES = test_takeover.cpp
SEP_SOURCES = $(SRCDIR)/de_mission_supervisor/sv_sep.cpp
SEP_TEST_SOURCES = test_sep.cpp
APPR_SOURCES = $(SRCDIR)/de_mission_supervisor/approval/sv_approval.cpp
APPR_TEST_SOURCES = test_approval.cpp
# TASK-07 A1: CMessageBuffer counter (broken fetch_add fix)
MSGBUF_SOURCES = $(SRCDIR)/de_broker/andruav_message_buffer.cpp
MSGBUF_TEST_SOURCES = test_message_buffer.cpp
# TASK-07 A2: bounded class-aware outbound queue + congestion meter
OUTQ_SOURCES = $(SRCDIR)/comm_server/de_outbound_queue.cpp
OUTQ_TEST_SOURCES = test_outbound_queue.cpp
# P4F-05: the launch-grant store + the pure launch decision
GRANT_SOURCES = $(SRCDIR)/de_mission_supervisor/launch/sv_launch_grant.cpp
GRANT_TEST_SOURCES = test_sv_launch_grant.cpp
DECIDE_SOURCES = $(SRCDIR)/de_mission_supervisor/launch/sv_launch_decide.cpp \
                 $(SRCDIR)/de_mission_supervisor/launch/sv_launch_grant.cpp \
                 $(SRCDIR)/de_mission_supervisor/geo/geo_core.cpp
DECIDE_TEST_SOURCES = test_sv_launch_decide.cpp
# TASK-SG-10: the retained journal-file store (header-only)
JRN_TEST_SOURCES = test_sv_journal.cpp
# MP-0212: the de_mavlink-restart re-check decision (pure)
NRC_TEST_SOURCES = test_sv_nav_recheck.cpp
# TASK-SU-06: the static-location policy (pure - parse + decide + class)
SLOC_SOURCES = $(SRCDIR)/de_broker/de_static_location_policy.cpp
SLOC_TEST_SOURCES = test_static_location_policy.cpp
# GL-0436: SWARM_MAVLINK server-only routing contract
SWARM_TEST_SOURCES = test_swarm_routing.cpp
# MP-0447: the supervisor IO shell - the real supervisor TUs linked
# whole, with test-only fakes (fakes/fake_sv_env.cpp) for the module
# bus, comm servers, units, config, capability registry and mission
# store. Objects live in svshell_obj/ so a basename that another target
# already builds (sv_core.o, ev_bus.o, ...) never collides or races.
SVSHELL_SV_SOURCES = \
	$(SRCDIR)/de_mission_supervisor/sv_supervisor.cpp \
	$(SRCDIR)/de_mission_supervisor/sv_core.cpp \
	$(SRCDIR)/de_mission_supervisor/sv_evidence.cpp \
	$(SRCDIR)/de_mission_supervisor/sv_package_io.cpp \
	$(SRCDIR)/de_mission_supervisor/sv_package_model.cpp \
	$(SRCDIR)/de_mission_supervisor/sv_sensor_lane.cpp \
	$(SRCDIR)/de_mission_supervisor/sv_sep.cpp \
	$(SRCDIR)/de_mission_supervisor/sv_action_bridge.cpp \
	$(SRCDIR)/de_mission_supervisor/sv_action_dispatch.cpp \
	$(SRCDIR)/de_mission_supervisor/alloc/alloc_assign.cpp \
	$(SRCDIR)/de_mission_supervisor/alloc/alloc_progress.cpp \
	$(SRCDIR)/de_mission_supervisor/alloc/sv_alloc.cpp \
	$(SRCDIR)/de_mission_supervisor/alloc/sv_takeover.cpp \
	$(SRCDIR)/de_mission_supervisor/approval/sv_approval.cpp \
	$(SRCDIR)/de_mission_supervisor/bus/ev_ack.cpp \
	$(SRCDIR)/de_mission_supervisor/bus/ev_bus.cpp \
	$(SRCDIR)/de_mission_supervisor/bus/ev_clock.cpp \
	$(SRCDIR)/de_mission_supervisor/bus/ev_cover.cpp \
	$(SRCDIR)/de_mission_supervisor/bus/ev_dedupe.cpp \
	$(SRCDIR)/de_mission_supervisor/bus/ev_delivery.cpp \
	$(SRCDIR)/de_mission_supervisor/bus/ev_envelope.cpp \
	$(SRCDIR)/de_mission_supervisor/bus/ev_facts.cpp \
	$(SRCDIR)/de_mission_supervisor/bus/ev_roster.cpp \
	$(SRCDIR)/de_mission_supervisor/expr/de_expr.cpp \
	$(SRCDIR)/de_mission_supervisor/expr/de_expr_geo.cpp \
	$(SRCDIR)/de_mission_supervisor/geo/geo_core.cpp \
	$(SRCDIR)/de_mission_supervisor/geo/geo_generators.cpp \
	$(SRCDIR)/de_mission_supervisor/inst/de_inst.cpp \
	$(SRCDIR)/de_mission_supervisor/launch/sv_launch_decide.cpp \
	$(SRCDIR)/de_mission_supervisor/launch/sv_launch_grant.cpp \
	$(SRCDIR)/de_mission_supervisor/sv_supervisor_parts/sv_supervisor_alloc.cpp \
	$(SRCDIR)/de_mission_supervisor/sv_supervisor_parts/sv_supervisor_approval.cpp \
	$(SRCDIR)/de_mission_supervisor/sv_supervisor_parts/sv_supervisor_facts.cpp \
	$(SRCDIR)/de_mission_supervisor/sv_supervisor_parts/sv_supervisor_fleet.cpp \
	$(SRCDIR)/de_mission_supervisor/sv_supervisor_parts/sv_supervisor_gcs.cpp \
	$(SRCDIR)/de_mission_supervisor/sv_supervisor_parts/sv_supervisor_inst.cpp \
	$(SRCDIR)/de_mission_supervisor/sv_supervisor_parts/sv_supervisor_launch.cpp \
	$(SRCDIR)/de_mission_supervisor/sv_supervisor_parts/sv_supervisor_op.cpp \
	$(SRCDIR)/de_mission_supervisor/sv_supervisor_parts/sv_supervisor_persist.cpp \
	$(SRCDIR)/de_mission_supervisor/sv_supervisor_parts/sv_supervisor_world.cpp \
	$(SRCDIR)/de_mission_supervisor/world/wm_core.cpp \
	$(SRCDIR)/de_mission_supervisor/world/wm_model.cpp
SVSHELL_SUPPORT_SOURCES = $(SRCDIR)/de_common/de_databus/cap_schema.cpp \
	$(SRCDIR)/de_broker/de_static_location_policy.cpp
SVSHELL_TEST_SOURCES = test_sv_shell.cpp fakes/fake_sv_env.cpp
SVSHELL_OBJECTS = $(addprefix svshell_obj/,$(addsuffix .o,$(basename \
	$(notdir $(SVSHELL_SV_SOURCES) $(SVSHELL_SUPPORT_SOURCES) \
	$(SVSHELL_TEST_SOURCES))))) svshell_obj/helpers_sh.o
SVSHELL_TARGET = test_sv_shell

# Object files
SV_OBJECTS = sv_package_model_core.o sv_evidence_core.o sv_core.o
SV_PKG_OBJECTS = sv_package_model_io.o sv_package_io.o sv_action_bridge.o
CAP_OBJECTS = de_capability_registry.o cap_schema.o
SV_DISPATCH_OBJECTS = sv_action_dispatch.o sv_action_bridge_dsp.o
SV_SENSOR_OBJECTS = sv_sensor_lane.o sv_evidence_sl.o sv_package_model_sl.o
EVIDENCE_OBJECTS = sv_evidence_pure.o
EV_BUS_OBJECTS = ev_envelope.o ev_dedupe.o ev_delivery.o ev_ack.o ev_cover.o ev_facts.o ev_bus.o
EV_FLEET_OBJECTS = ev_clock.o ev_roster.o
GEO_PROJ_OBJECTS = de_geo_projector.o helpers.o
PERM_OBJECTS = andruav_permission_map.o andruav_unit.o helpers_perm.o
WM_CORE_OBJECTS = wm_core.o wm_model.o
EXPR_OBJECTS = de_expr.o de_expr_geo.o
GEO_OBJECTS = geo_core.o geo_generators.o
INST_OBJECTS = de_inst.o
SV_CORE_TEST_OBJECTS = test_sv_core.o
SV_PATTERNS_TEST_OBJECTS = test_sv_patterns.o
SV_PKG_TEST_OBJECTS = test_sv_package.o
CAP_TEST_OBJECTS = test_cap_registry.o
SV_DISPATCH_TEST_OBJECTS = test_sv_dispatch.o
SV_SENSOR_TEST_OBJECTS = test_sv_sensor_lane.o
EV_BUS_TEST_OBJECTS = test_ev_bus.o
EV_FACTS_TEST_OBJECTS = test_ev_facts.o
EV_FLEET_TEST_OBJECTS = test_ev_fleet.o
GEO_PROJ_TEST_OBJECTS = test_static_geo_projection.o
PERM_TEST_OBJECTS = test_permission_map.o
WM_CORE_TEST_OBJECTS = test_wm_core.o
EVIDENCE_TEST_OBJECTS = test_sv_evidence.o
EXPR_TEST_OBJECTS = test_expr.o
GEO_TEST_OBJECTS = test_geo.o
INST_TEST_OBJECTS = test_de_inst.o
ALLOC_OBJECTS = alloc_assign.o sv_alloc.o
ALLOC_TEST_OBJECTS = test_alloc.o
TKO_OBJECTS = alloc_progress.o sv_takeover.o
TKO_TEST_OBJECTS = test_takeover.o
SEP_OBJECTS = sv_sep.o
SEP_TEST_OBJECTS = test_sep.o
APPR_OBJECTS = sv_approval.o
APPR_TEST_OBJECTS = test_approval.o
MSGBUF_OBJECTS = andruav_message_buffer.o
MSGBUF_TEST_OBJECTS = test_message_buffer.o
OUTQ_OBJECTS = de_outbound_queue.o
OUTQ_TEST_OBJECTS = test_outbound_queue.o
GRANT_OBJECTS = sv_launch_grant_t.o
GRANT_TEST_OBJECTS = test_sv_launch_grant.o
DECIDE_OBJECTS = sv_launch_decide_t.o sv_launch_grant_t.o geo_core_lg.o
DECIDE_TEST_OBJECTS = test_sv_launch_decide.o

# Target executables
SV_CORE_TARGET = test_sv_core
SV_PKG_TARGET = test_sv_package
CAP_TARGET = test_cap_registry
SV_DISPATCH_TARGET = test_sv_dispatch
SV_PKG_FILE_TARGET = test_sv_package_file
SV_SENSOR_TARGET = test_sv_sensor_lane
EV_BUS_TARGET = test_ev_bus
EV_FACTS_TARGET = test_ev_facts
EV_FLEET_TARGET = test_ev_fleet
GEO_PROJ_TARGET = test_static_geo_projection
PERM_TARGET = test_permission_map
WM_CORE_TARGET = test_wm_core
SV_OPC_TARGET = test_sv_op_control
SV_FENCES_TARGET = test_sv_fences
SV_EVIDENCE_TARGET = test_sv_evidence
EXPR_TARGET = test_expr
GEO_TARGET = test_geo
SV_PATTERNS_TARGET = test_sv_patterns
INST_TARGET = test_de_inst
ALLOC_TARGET = test_alloc
TKO_TARGET = test_takeover
SEP_TARGET = test_sep
APPR_TARGET = test_approval
MSGBUF_TARGET = test_message_buffer
OUTQ_TARGET = test_outbound_queue
GRANT_TARGET = test_sv_launch_grant
DECIDE_TARGET = test_sv_launch_decide
JRN_TARGET = test_sv_journal
NRC_TARGET = test_sv_nav_recheck
SLOC_TARGET = test_static_location_policy
MADV_TARGET = test_module_advert
MODULE_STOP_TARGET = test_module_stop
SERVER_LINE_TARGET = test_server_line
SWARM_TARGET = test_swarm_routing
LOCAL_SERVER_ACTION_TARGET = test_local_server_action
LOCAL_SERVER_ACTION_SUPERVISOR_OBJECTS = $(filter-out svshell_obj/test_sv_shell.o svshell_obj/fake_sv_env.o,$(SVSHELL_OBJECTS))

.PHONY: all test run sv-core sv-package cap-registry sv-dispatch sv-package-file sv-sensor-lane ev-bus ev-fleet ev-facts geo-projection permission-map wm-core sv-op-control sv-fences sv-evidence expr geo-core sv-patterns de-inst alloc takeover sep approval message-buffer outbound-queue sv-launch-grant sv-launch-decide run-sv-core run-sv-package run-cap-registry run-sv-dispatch run-sv-package-file run-sv-sensor-lane run-ev-bus run-ev-fleet run-ev-facts run-geo-projection run-permission-map run-wm-core run-sv-op-control run-sv-fences run-sv-evidence run-expr run-geo-core run-sv-patterns run-de-inst run-alloc run-takeover run-sep run-approval run-message-buffer run-outbound-queue run-sv-launch-grant run-sv-launch-decide sv-journal run-sv-journal nav-recheck run-nav-recheck static-location-policy run-static-location-policy module-advert run-module-advert module-stop run-module-stop server-line run-server-line swarm-routing run-swarm-routing local-server-action run-local-server-action sv-shell run-sv-shell clean help

all: sv-core sv-package cap-registry sv-dispatch sv-package-file sv-sensor-lane ev-bus ev-fleet ev-facts geo-projection permission-map wm-core sv-op-control sv-fences sv-evidence expr geo-core sv-patterns de-inst alloc takeover sep approval message-buffer outbound-queue sv-launch-grant sv-launch-decide sv-journal nav-recheck static-location-policy module-advert module-stop server-line swarm-routing local-server-action sv-shell

sv-core: $(SV_CORE_TARGET)

sv-package: $(SV_PKG_TARGET)

cap-registry: $(CAP_TARGET)

sv-dispatch: $(SV_DISPATCH_TARGET)

sv-package-file: $(SV_PKG_FILE_TARGET)

sv-sensor-lane: $(SV_SENSOR_TARGET)

ev-bus: $(EV_BUS_TARGET)

ev-facts: $(EV_FACTS_TARGET)

ev-fleet: $(EV_FLEET_TARGET)

geo-projection: $(GEO_PROJ_TARGET)

permission-map: $(PERM_TARGET)

wm-core: $(WM_CORE_TARGET)

sv-op-control: $(SV_OPC_TARGET)

sv-fences: $(SV_FENCES_TARGET)

sv-evidence: $(SV_EVIDENCE_TARGET)

expr: $(EXPR_TARGET)

geo-core: $(GEO_TARGET)

sv-patterns: $(SV_PATTERNS_TARGET)

de-inst: $(INST_TARGET)

alloc: $(ALLOC_TARGET)

takeover: $(TKO_TARGET)

sep: $(SEP_TARGET)

approval: $(APPR_TARGET)

message-buffer: $(MSGBUF_TARGET)

outbound-queue: $(OUTQ_TARGET)

sv-launch-grant: $(GRANT_TARGET)

sv-launch-decide: $(DECIDE_TARGET)

# header-only: de_package_file restore on a failed load (review 6.1)
$(SV_PKG_FILE_TARGET): test_sv_package_file.cpp $(SRCDIR)/de_mission_supervisor/sv_package_file.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ test_sv_package_file.cpp

# P4A-09: header-only 1094 op-control parse + schedule decisions
$(SV_OPC_TARGET): test_sv_op_control.cpp $(SRCDIR)/de_mission_supervisor/sv_op_control.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ test_sv_op_control.cpp

# P4A-12: header-only fence install plan (erase-then-install decision)
$(SV_FENCES_TARGET): test_sv_fences.cpp $(SRCDIR)/de_mission_supervisor/sv_fences.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ test_sv_fences.cpp

# TASK-SG-10: header-only retained-journal store (list/page/prune)
nav-recheck: $(NRC_TARGET)

$(NRC_TARGET): $(NRC_TEST_SOURCES) $(SRCDIR)/de_mission_supervisor/sv_types.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -I../3rdparty -o $@ $(NRC_TEST_SOURCES)

sv-journal: $(JRN_TARGET)

$(JRN_TARGET): test_sv_journal.cpp $(SRCDIR)/de_mission_supervisor/sv_journal_store.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ test_sv_journal.cpp

# TASK-SU-06: the static-location policy - own rule, not the shared
# multi-object pattern (review A2.4: that rule races under make -j)
static-location-policy: $(SLOC_TARGET)

$(SLOC_TARGET): $(SLOC_TEST_SOURCES) $(SLOC_SOURCES) $(SRCDIR)/de_broker/de_static_location_policy.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -I../3rdparty -o $@ $(SLOC_TEST_SOURCES) $(SLOC_SOURCES)

# DE-0203: pure module-advert validator (de_module_advert.hpp)
module-advert: $(MADV_TARGET)

$(MADV_TARGET): test_module_advert.cpp $(SRCDIR)/de_broker/de_module_advert.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ test_module_advert.cpp

# GL-0476: pure intentional-stop decisions shared by the UDP and unix paths
module-stop: $(MODULE_STOP_TARGET)

$(MODULE_STOP_TARGET): test_module_stop.cpp $(SRCDIR)/de_broker/de_module_stop.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ test_module_stop.cpp

# AN-0301: the de_comm server-line start switch (header only)
server-line: $(SERVER_LINE_TARGET)

$(SERVER_LINE_TARGET): test_server_line.cpp $(SRCDIR)/comm_server/server_line.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ test_server_line.cpp

# MP-0435 (D8): the core test drives CSvAlloc end to end (two runs, one
# table) so it links the alloc objects the alloc target already builds
$(SV_CORE_TARGET): $(SV_OBJECTS) $(INST_OBJECTS) sv_sep.o $(EXPR_OBJECTS) $(GEO_OBJECTS) sv_package_io.o sv_launch_decide_t.o sv_launch_grant_t.o $(ALLOC_OBJECTS) $(SV_CORE_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^ -lcrypto

$(SV_PKG_TARGET): $(SV_PKG_OBJECTS) sv_launch_decide_t.o sv_launch_grant_t.o geo_core_lg.o $(SV_PKG_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^ -lcrypto

sv_package_model_core.o: $(SRCDIR)/de_mission_supervisor/sv_package_model.cpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $<

sv_evidence_core.o: $(SRCDIR)/de_mission_supervisor/sv_evidence.cpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $<

sv_core.o: $(SRCDIR)/de_mission_supervisor/sv_core.cpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $<

sv_package_model_io.o: $(SRCDIR)/de_mission_supervisor/sv_package_model.cpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $<

sv_package_io.o: $(SRCDIR)/de_mission_supervisor/sv_package_io.cpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $<

sv_action_bridge.o: $(SRCDIR)/de_mission_supervisor/sv_action_bridge.cpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $<

$(SV_CORE_TEST_OBJECTS): $(SV_CORE_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(SV_CORE_TEST_SOURCES)

# P4B-03A: the pattern-compiled package walk (same core objects as
# test_sv_core; fixture synced from the webclient goldens)
$(SV_PATTERNS_TARGET): $(SV_OBJECTS) $(INST_OBJECTS) sv_sep.o $(EXPR_OBJECTS) $(GEO_OBJECTS) sv_package_io.o sv_launch_decide_t.o sv_launch_grant_t.o $(SV_PATTERNS_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^ -lcrypto

$(SV_PATTERNS_TEST_OBJECTS): $(SV_PATTERNS_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(SV_PATTERNS_TEST_SOURCES)

$(SV_PKG_TEST_OBJECTS): $(SV_PKG_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(SV_PKG_TEST_SOURCES)

$(CAP_TARGET): $(CAP_OBJECTS) $(CAP_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^

# MP-0510: includes ../version.h for the comm bridge state - needs the
# same __APP__VERSION__ stub the other version.h consumers get
de_capability_registry.o: $(SRCDIR)/de_broker/de_capability_registry.cpp
	$(CXX) $(CXXFLAGS) -D__APP__VERSION__='"test"' $(INCLUDES) -c -o $@ $<

cap_schema.o: $(SRCDIR)/de_common/de_databus/cap_schema.cpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $<

$(CAP_TEST_OBJECTS): $(CAP_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(CAP_TEST_SOURCES)

# the dispatch planner resolves actions with de_common's capFindAction
$(SV_DISPATCH_TARGET): $(SV_DISPATCH_OBJECTS) cap_schema.o $(SV_DISPATCH_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^

sv_action_dispatch.o: $(SRCDIR)/de_mission_supervisor/sv_action_dispatch.cpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $<

sv_action_bridge_dsp.o: $(SRCDIR)/de_mission_supervisor/sv_action_bridge.cpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $<

$(SV_DISPATCH_TEST_OBJECTS): $(SV_DISPATCH_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(SV_DISPATCH_TEST_SOURCES)

# the sensor lane + the package model (SvPackage copy ctor / indexes);
# cap_schema.o resolves the PF-01 claim flags through capFindAction;
# sv_action_dispatch.o provides ISvCapRegistryView::resolveCamNamespace
# (MP-0215 perceive_<cam> claim routing) - its own planner's
# svBuildActionCommand ref is served by sv_action_bridge_dsp.o
$(SV_SENSOR_TARGET): $(SV_SENSOR_OBJECTS) $(INST_OBJECTS) sv_sep.o $(EXPR_OBJECTS) $(GEO_OBJECTS) sv_package_io.o cap_schema.o sv_action_dispatch.o sv_action_bridge_dsp.o wm_core.o $(SV_SENSOR_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^ -lcrypto

sv_sensor_lane.o: $(SRCDIR)/de_mission_supervisor/sv_sensor_lane.cpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $<

sv_evidence_sl.o: $(SRCDIR)/de_mission_supervisor/sv_evidence.cpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $<

sv_package_model_sl.o: $(SRCDIR)/de_mission_supervisor/sv_package_model.cpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $<

$(SV_SENSOR_TEST_OBJECTS): $(SV_SENSOR_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(SV_SENSOR_TEST_SOURCES)

# P4A-04: the 1090 fleet event bus (envelope + dedupe + bus glue)
$(EV_BUS_TARGET): $(EV_BUS_OBJECTS) $(EV_BUS_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^ -pthread

$(EV_BUS_OBJECTS): %.o: $(SRCDIR)/de_mission_supervisor/bus/%.cpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $<

$(EV_BUS_TEST_OBJECTS): $(EV_BUS_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(EV_BUS_TEST_SOURCES)

# P4F-03: fact coverage + replay index + sticky delivery + relay rules
$(EV_FACTS_TARGET): $(EV_BUS_OBJECTS) $(EV_FACTS_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^ -pthread -lcrypto

$(EV_FACTS_TEST_OBJECTS): $(EV_FACTS_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(EV_FACTS_TEST_SOURCES)

# P4A-07: the fleet clock + roster (pure cores, fake-clock driven)
$(EV_FLEET_TARGET): $(EV_FLEET_OBJECTS) $(EV_FLEET_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^

$(EV_FLEET_OBJECTS): %.o: $(SRCDIR)/de_mission_supervisor/bus/%.cpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $<

$(EV_FLEET_TEST_OBJECTS): $(EV_FLEET_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(EV_FLEET_TEST_SOURCES)

# the static geo projector (TASK-SU-04) + helpers.cpp for
# get_time_usec_monotonic; __APP__VERSION__ stub for version.h
$(GEO_PROJ_TARGET): $(GEO_PROJ_OBJECTS) $(GEO_PROJ_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^

de_geo_projector.o: $(SRCDIR)/de_geo/de_geo_projector.cpp
	$(CXX) $(CXXFLAGS) -D__APP__VERSION__='"test"' $(INCLUDES) -c -o $@ $<

helpers.o: $(SRCDIR)/de_common/helpers/helpers.cpp
	$(CXX) $(CXXFLAGS) -D__APP__VERSION__='"test"' $(INCLUDES) -c -o $@ $<

$(GEO_PROJ_TEST_OBJECTS): $(GEO_PROJ_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(GEO_PROJ_TEST_SOURCES)

# the permission map + the party registry (is_gcs lookup);
# -I../3rdparty for the plog headers pulled in by andruav_unit.hpp;
# __APP__VERSION__ stub for version.h via helpers.cpp
$(PERM_TARGET): $(PERM_OBJECTS) $(PERM_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^

andruav_permission_map.o: $(SRCDIR)/comm_server/andruav_permission_map.cpp
	$(CXX) $(CXXFLAGS) -D__APP__VERSION__='"test"' $(INCLUDES) -I../3rdparty -c -o $@ $<

andruav_unit.o: $(SRCDIR)/comm_server/andruav_unit.cpp
	$(CXX) $(CXXFLAGS) -D__APP__VERSION__='"test"' $(INCLUDES) -I../3rdparty -c -o $@ $<

helpers_perm.o: $(SRCDIR)/de_common/helpers/helpers.cpp
	$(CXX) $(CXXFLAGS) -D__APP__VERSION__='"test"' $(INCLUDES) -I../3rdparty -c -o $@ $<

$(PERM_TEST_OBJECTS): $(PERM_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) -D__APP__VERSION__='"test"' $(INCLUDES) -I../3rdparty -c $(PERM_TEST_SOURCES)

local-server-action: $(LOCAL_SERVER_ACTION_TARGET)

andruav_parser_local_server_action.o: $(SRCDIR)/comm_server/andruav_parser.cpp
	$(CXX) $(CXXFLAGS) -D__APP__VERSION__='"test"' $(INCLUDES) -I../3rdparty -c -o $@ $<

andruav_permission_map_local_server_action.o: $(SRCDIR)/comm_server/andruav_permission_map.cpp
	$(CXX) $(CXXFLAGS) -D__APP__VERSION__='"test"' $(INCLUDES) -I../3rdparty -c -o $@ $<

fake_sv_env_no_parser.o: fakes/fake_sv_env.cpp fakes/fake_sv_env.hpp
	$(CXX) $(CXXFLAGS) -D__APP__VERSION__='"test"' -DFAKE_SV_ENV_WITH_PARSER_FAKE=0 $(INCLUDES) -I../3rdparty -c -o $@ $<

test_local_server_action.o: test_local_server_action.cpp
	$(CXX) $(CXXFLAGS) -D__APP__VERSION__='"test"' $(INCLUDES) -I../3rdparty -c -o $@ $<

$(LOCAL_SERVER_ACTION_TARGET): andruav_parser_local_server_action.o andruav_permission_map_local_server_action.o fake_sv_env_no_parser.o test_local_server_action.o $(LOCAL_SERVER_ACTION_SUPERVISOR_OBJECTS)
	$(CXX) $(CXXFLAGS) -o $@ $^ -lpthread -lcrypto

run-local-server-action: $(LOCAL_SERVER_ACTION_TARGET)
	./$(LOCAL_SERVER_ACTION_TARGET)

run-sv-core: $(SV_CORE_TARGET)
	./$(SV_CORE_TARGET)

run-sv-package: $(SV_PKG_TARGET)
	./$(SV_PKG_TARGET)

run-cap-registry: $(CAP_TARGET)
	./$(CAP_TARGET)

run-sv-dispatch: $(SV_DISPATCH_TARGET)
	./$(SV_DISPATCH_TARGET)

run-sv-package-file: $(SV_PKG_FILE_TARGET)
	./$(SV_PKG_FILE_TARGET)

run-sv-sensor-lane: $(SV_SENSOR_TARGET)
	./$(SV_SENSOR_TARGET)

run-ev-bus: $(EV_BUS_TARGET)
	./$(EV_BUS_TARGET)

run-ev-facts: $(EV_FACTS_TARGET)
	./$(EV_FACTS_TARGET)

run-ev-fleet: $(EV_FLEET_TARGET)
	./$(EV_FLEET_TARGET)

run-geo-projection: $(GEO_PROJ_TARGET)
	./$(GEO_PROJ_TARGET)

run-permission-map: $(PERM_TARGET)
	./$(PERM_TARGET)

# P4A-08: the world model core (shared conformance vectors, -lcrypto
# for the digest check)
$(WM_CORE_TARGET): $(WM_CORE_OBJECTS) $(WM_CORE_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^ -lcrypto

$(WM_CORE_OBJECTS): %.o: $(SRCDIR)/de_mission_supervisor/world/%.cpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $<

$(WM_CORE_TEST_OBJECTS): $(WM_CORE_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(WM_CORE_TEST_SOURCES)

run-wm-core: $(WM_CORE_TARGET)
	./$(WM_CORE_TARGET)

run-sv-op-control: $(SV_OPC_TARGET)
	./$(SV_OPC_TARGET)

run-sv-fences: $(SV_FENCES_TARGET)
	./$(SV_FENCES_TARGET)

# P4F-02: the fact store (pure - no supervisor types beyond sv_types)
$(SV_EVIDENCE_TARGET): $(EVIDENCE_OBJECTS) $(EVIDENCE_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^

$(EVIDENCE_OBJECTS): $(EVIDENCE_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $(EVIDENCE_SOURCES)

$(EVIDENCE_TEST_OBJECTS): $(EVIDENCE_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(EVIDENCE_TEST_SOURCES)

run-sv-evidence: $(SV_EVIDENCE_TARGET)
	./$(SV_EVIDENCE_TARGET)

# P4B-02: the DE-EXPR/1 expression language (shared conformance
# vectors with the TS twin, expr_vectors.json); P4B-03 wires the geo
# builtins to geo_core
# geo_core.o comes from GEO_SOURCES/GEO_OBJECTS below (shared with test_geo)
$(EXPR_TARGET): $(EXPR_OBJECTS) geo_core.o $(EXPR_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^

$(EXPR_OBJECTS): %.o: $(SRCDIR)/de_mission_supervisor/expr/%.cpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $<

$(EXPR_TEST_OBJECTS): $(EXPR_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(EXPR_TEST_SOURCES)

run-expr: $(EXPR_TARGET)
	./$(EXPR_TARGET)

# P4B-03: the geo core + generators (shared conformance vectors with
# the TS twin, geo_vectors.json)
$(GEO_TARGET): $(GEO_OBJECTS) $(GEO_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^

$(GEO_OBJECTS): %.o: $(SRCDIR)/de_mission_supervisor/geo/%.cpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $<

$(GEO_TEST_OBJECTS): $(GEO_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(GEO_TEST_SOURCES)

run-geo-core: $(GEO_TARGET)
	./$(GEO_TARGET)

run-sv-patterns: $(SV_PATTERNS_TARGET)
	./$(SV_PATTERNS_TARGET)

# P4B-04: the instantiation pipeline (shared conformance vectors with
# the TS twin, inst_vectors.json); expr+geo objects shared with their
# own targets, sv_package_io supplies svSha256Hex (-lcrypto)
$(INST_OBJECTS): $(INST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(INST_SOURCES)

$(INST_TEST_OBJECTS): $(INST_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(INST_TEST_SOURCES)

$(INST_TARGET): $(INST_OBJECTS) sv_sep.o $(EXPR_OBJECTS) $(GEO_OBJECTS) sv_package_model_io.o sv_package_io.o $(INST_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^ -lcrypto

run-de-inst: $(INST_TARGET)
	./$(INST_TARGET)

# P4B-05: the pure allocation assignment (shared conformance vectors with
# the TS twin, alloc_vectors.json); same objects the instantiation test
# links (expr + geo + canonical JSON + svSha256Hex/-lcrypto)
$(ALLOC_OBJECTS): %.o: $(SRCDIR)/de_mission_supervisor/alloc/%.cpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $<

$(ALLOC_TEST_OBJECTS): $(ALLOC_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(ALLOC_TEST_SOURCES)

$(ALLOC_TARGET): $(ALLOC_OBJECTS) $(INST_OBJECTS) sv_sep.o $(EXPR_OBJECTS) $(GEO_OBJECTS) sv_package_model_io.o sv_package_io.o $(ALLOC_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^ -lcrypto

run-alloc: $(ALLOC_TARGET)
	./$(ALLOC_TARGET)

# P4B-06: sector progress + takeover - the pure merge/rank/timing rules
# (geo_core supplies geoDist) and the state machine's orphan, claim and
# release behaviour on a hooked fake fleet
$(TKO_OBJECTS): %.o: $(SRCDIR)/de_mission_supervisor/alloc/%.cpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $<

$(TKO_TEST_OBJECTS): $(TKO_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(TKO_TEST_SOURCES)

$(TKO_TARGET): $(TKO_OBJECTS) geo_core.o $(TKO_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^

run-takeover: $(TKO_TARGET)
	./$(TKO_TARGET)

# P4B-07: the separation-monitor decision (shared conformance vectors
# with the TS twin, sep_vectors.json); geo_core supplies geoDist
$(SEP_OBJECTS): $(SEP_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(SEP_SOURCES)

$(SEP_TEST_OBJECTS): $(SEP_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(SEP_TEST_SOURCES)

$(SEP_TARGET): $(SEP_OBJECTS) geo_core.o $(SEP_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^

run-sep: $(SEP_TARGET)
	./$(SEP_TARGET)

# P4B-09: the approval state machine (pure - no supervisor types beyond
# sv_types / nlohmann json)
$(APPR_OBJECTS): $(APPR_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(APPR_SOURCES)

$(APPR_TEST_OBJECTS): $(APPR_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(APPR_TEST_SOURCES)

$(APPR_TARGET): $(APPR_OBJECTS) $(APPR_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^

run-approval: $(APPR_TARGET)
	./$(APPR_TARGET)

# TASK-07 A1: the CMessageBuffer counter fix (one object per rule -
# the multi-rename pattern races under make -j)
$(MSGBUF_OBJECTS): $(MSGBUF_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $(MSGBUF_SOURCES)

$(MSGBUF_TEST_OBJECTS): $(MSGBUF_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $(MSGBUF_TEST_SOURCES)

$(MSGBUF_TARGET): $(MSGBUF_OBJECTS) $(MSGBUF_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^ -pthread

run-message-buffer: $(MSGBUF_TARGET)
	./$(MSGBUF_TARGET)

# TASK-07 A2: the bounded class-aware outbound queue + congestion meter
$(OUTQ_OBJECTS): $(OUTQ_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $(OUTQ_SOURCES)

$(OUTQ_TEST_OBJECTS): $(OUTQ_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $(OUTQ_TEST_SOURCES)

$(OUTQ_TARGET): $(OUTQ_OBJECTS) $(OUTQ_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^ -pthread

run-outbound-queue: $(OUTQ_TARGET)
	./$(OUTQ_TARGET)

# P4F-05 step 1/2: the launch-grant store + the pure launch decision.
# Dedicated rules (not the shared %.o pattern) so -j cannot race the
# two launch objects against each other's prerequisites.
sv_launch_grant_t.o: $(SRCDIR)/de_mission_supervisor/launch/sv_launch_grant.cpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $<

sv_launch_decide_t.o: $(SRCDIR)/de_mission_supervisor/launch/sv_launch_decide.cpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $<

geo_core_lg.o: $(SRCDIR)/de_mission_supervisor/geo/geo_core.cpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $<

$(GRANT_TEST_OBJECTS): $(GRANT_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $(GRANT_TEST_SOURCES)

$(DECIDE_TEST_OBJECTS): $(DECIDE_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $(DECIDE_TEST_SOURCES)

$(GRANT_TARGET): $(GRANT_OBJECTS) $(GRANT_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^

$(DECIDE_TARGET): $(DECIDE_OBJECTS) $(DECIDE_TEST_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^

run-sv-launch-grant: $(GRANT_TARGET)
	./$(GRANT_TARGET)

run-sv-launch-decide: $(DECIDE_TARGET)
	./$(DECIDE_TARGET)

run-sv-journal: $(JRN_TARGET)
	./$(JRN_TARGET)

run-nav-recheck: $(NRC_TARGET)
	./$(NRC_TARGET)

run-module-advert: $(MADV_TARGET)
	./$(MADV_TARGET)

run-module-stop: $(MODULE_STOP_TARGET)
	./$(MODULE_STOP_TARGET)

run-server-line: $(SERVER_LINE_TARGET)
	./$(SERVER_LINE_TARGET)

$(SWARM_TARGET): $(SWARM_TEST_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $(SWARM_TEST_SOURCES)

run-swarm-routing: $(SWARM_TARGET)
	./$(SWARM_TARGET)

run-static-location-policy: $(SLOC_TARGET)
	./$(SLOC_TARGET)

# MP-0447: the supervisor IO shell. Pattern rules feed svshell_obj/ from
# every supervisor subdir; -I../3rdparty covers the plog includes the
# shell headers pull in (same as the main build's ./3rdparty path).
sv-shell: $(SVSHELL_TARGET)

svshell_obj:
	mkdir -p $@

svshell_obj/%.o: $(SRCDIR)/de_mission_supervisor/%.cpp | svshell_obj
	$(CXX) $(CXXFLAGS) $(INCLUDES) -I../3rdparty -c -o $@ $<

svshell_obj/%.o: $(SRCDIR)/de_mission_supervisor/alloc/%.cpp | svshell_obj
	$(CXX) $(CXXFLAGS) $(INCLUDES) -I../3rdparty -c -o $@ $<

svshell_obj/%.o: $(SRCDIR)/de_mission_supervisor/approval/%.cpp | svshell_obj
	$(CXX) $(CXXFLAGS) $(INCLUDES) -I../3rdparty -c -o $@ $<

svshell_obj/%.o: $(SRCDIR)/de_mission_supervisor/bus/%.cpp | svshell_obj
	$(CXX) $(CXXFLAGS) $(INCLUDES) -I../3rdparty -c -o $@ $<

svshell_obj/%.o: $(SRCDIR)/de_mission_supervisor/expr/%.cpp | svshell_obj
	$(CXX) $(CXXFLAGS) $(INCLUDES) -I../3rdparty -c -o $@ $<

svshell_obj/%.o: $(SRCDIR)/de_mission_supervisor/geo/%.cpp | svshell_obj
	$(CXX) $(CXXFLAGS) $(INCLUDES) -I../3rdparty -c -o $@ $<

svshell_obj/%.o: $(SRCDIR)/de_mission_supervisor/inst/%.cpp | svshell_obj
	$(CXX) $(CXXFLAGS) $(INCLUDES) -I../3rdparty -c -o $@ $<

svshell_obj/%.o: $(SRCDIR)/de_mission_supervisor/launch/%.cpp | svshell_obj
	$(CXX) $(CXXFLAGS) $(INCLUDES) -I../3rdparty -c -o $@ $<

svshell_obj/%.o: $(SRCDIR)/de_mission_supervisor/sv_supervisor_parts/%.cpp | svshell_obj
	$(CXX) $(CXXFLAGS) $(INCLUDES) -I../3rdparty -c -o $@ $<

svshell_obj/%.o: $(SRCDIR)/de_mission_supervisor/world/%.cpp | svshell_obj
	$(CXX) $(CXXFLAGS) $(INCLUDES) -I../3rdparty -c -o $@ $<

svshell_obj/cap_schema.o: $(SRCDIR)/de_common/de_databus/cap_schema.cpp | svshell_obj
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c -o $@ $<

svshell_obj/de_static_location_policy.o: $(SRCDIR)/de_broker/de_static_location_policy.cpp | svshell_obj
	$(CXX) $(CXXFLAGS) $(INCLUDES) -I../3rdparty -c -o $@ $<

# __APP__VERSION__ stub for version.h (same as helpers.o above)
svshell_obj/helpers_sh.o: $(SRCDIR)/de_common/helpers/helpers.cpp | svshell_obj
	$(CXX) $(CXXFLAGS) -D__APP__VERSION__='"test"' $(INCLUDES) -c -o $@ $<

svshell_obj/%.o: fakes/%.cpp | svshell_obj
	$(CXX) $(CXXFLAGS) $(INCLUDES) -I../3rdparty -c -o $@ $<

svshell_obj/%.o: %.cpp | svshell_obj
	$(CXX) $(CXXFLAGS) $(INCLUDES) -I../3rdparty -c -o $@ $<

$(SVSHELL_TARGET): $(SVSHELL_OBJECTS)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $^ -lpthread -lcrypto

run-sv-shell: $(SVSHELL_TARGET)
	./$(SVSHELL_TARGET)

test: $(SV_CORE_TARGET) $(SV_PKG_TARGET) $(CAP_TARGET) $(SV_DISPATCH_TARGET) $(SV_PKG_FILE_TARGET) $(SV_SENSOR_TARGET) $(EV_BUS_TARGET) $(EV_FACTS_TARGET) $(EV_FLEET_TARGET) $(GEO_PROJ_TARGET) $(PERM_TARGET) $(WM_CORE_TARGET) $(SV_OPC_TARGET) $(SV_FENCES_TARGET) $(SV_EVIDENCE_TARGET) $(EXPR_TARGET) $(GEO_TARGET) $(SV_PATTERNS_TARGET) $(INST_TARGET) $(ALLOC_TARGET) $(TKO_TARGET) $(SEP_TARGET) $(APPR_TARGET) $(MSGBUF_TARGET) $(OUTQ_TARGET) $(GRANT_TARGET) $(DECIDE_TARGET) $(JRN_TARGET) $(NRC_TARGET) $(SLOC_TARGET) $(MADV_TARGET) $(MODULE_STOP_TARGET) $(SERVER_LINE_TARGET) $(SWARM_TARGET) $(LOCAL_SERVER_ACTION_TARGET) $(SVSHELL_TARGET)
	./$(SV_CORE_TARGET)
	./$(SV_PKG_TARGET)
	./$(CAP_TARGET)
	./$(SV_DISPATCH_TARGET)
	./$(SV_PKG_FILE_TARGET)
	./$(SV_SENSOR_TARGET)
	./$(EV_BUS_TARGET)
	./$(EV_FACTS_TARGET)
	./$(EV_FLEET_TARGET)
	./$(GEO_PROJ_TARGET)
	./$(PERM_TARGET)
	./$(WM_CORE_TARGET)
	./$(SV_OPC_TARGET)
	./$(SV_FENCES_TARGET)
	./$(SV_EVIDENCE_TARGET)
	./$(EXPR_TARGET)
	./$(GEO_TARGET)
	./$(SV_PATTERNS_TARGET)
	./$(INST_TARGET)
	./$(ALLOC_TARGET)
	./$(TKO_TARGET)
	./$(SEP_TARGET)
	./$(APPR_TARGET)
	./$(MSGBUF_TARGET)
	./$(OUTQ_TARGET)
	./$(GRANT_TARGET)
	./$(DECIDE_TARGET)
	./$(JRN_TARGET)
	./$(NRC_TARGET)
	./$(SLOC_TARGET)
	./$(MADV_TARGET)
	./$(MODULE_STOP_TARGET)
	./$(SERVER_LINE_TARGET)
	./$(SWARM_TARGET)
	./$(LOCAL_SERVER_ACTION_TARGET)
	./$(SVSHELL_TARGET)

run: test

clean:
	rm -f *.d $(SV_OBJECTS) $(SV_PKG_OBJECTS) $(CAP_OBJECTS) $(SV_DISPATCH_OBJECTS) $(SV_SENSOR_OBJECTS) $(EV_BUS_OBJECTS) $(EV_FLEET_OBJECTS) $(GEO_PROJ_OBJECTS) $(PERM_OBJECTS) $(WM_CORE_OBJECTS) $(EVIDENCE_OBJECTS) $(EXPR_OBJECTS) $(GEO_OBJECTS) $(INST_OBJECTS) $(ALLOC_OBJECTS) $(TKO_OBJECTS) $(TKO_TEST_OBJECTS) $(SEP_OBJECTS) $(SEP_TEST_OBJECTS) $(APPR_OBJECTS) $(APPR_TEST_OBJECTS) $(MSGBUF_OBJECTS) $(MSGBUF_TEST_OBJECTS) $(OUTQ_OBJECTS) $(OUTQ_TEST_OBJECTS) $(SV_CORE_TEST_OBJECTS) $(SV_PKG_TEST_OBJECTS) $(CAP_TEST_OBJECTS) $(SV_DISPATCH_TEST_OBJECTS) $(SV_SENSOR_TEST_OBJECTS) $(EV_BUS_TEST_OBJECTS) $(EV_FACTS_TEST_OBJECTS) $(EV_FLEET_TEST_OBJECTS) $(GEO_PROJ_TEST_OBJECTS) $(PERM_TEST_OBJECTS) $(WM_CORE_TEST_OBJECTS) $(EVIDENCE_TEST_OBJECTS) $(EXPR_TEST_OBJECTS) $(GEO_TEST_OBJECTS) $(INST_TEST_OBJECTS) $(SV_PATTERNS_TEST_OBJECTS) $(ALLOC_TEST_OBJECTS) $(SV_CORE_TARGET) $(SV_PKG_TARGET) $(CAP_TARGET) $(SV_DISPATCH_TARGET) $(SV_PKG_FILE_TARGET) $(SV_SENSOR_TARGET) $(EV_BUS_TARGET) $(EV_FACTS_TARGET) $(EV_FLEET_TARGET) $(GEO_PROJ_TARGET) $(PERM_TARGET) $(WM_CORE_TARGET) $(SV_OPC_TARGET) $(SV_FENCES_TARGET) $(SV_EVIDENCE_TARGET) $(EXPR_TARGET) $(GEO_TARGET) $(SV_PATTERNS_TARGET) $(INST_TARGET) $(ALLOC_TARGET) $(TKO_TARGET) $(SEP_TARGET) $(APPR_TARGET) $(MSGBUF_TARGET) $(OUTQ_TARGET) $(JRN_TARGET) $(JRN_TEST_SOURCES:.cpp=.o) $(NRC_TARGET) $(SLOC_TARGET) $(MADV_TARGET) $(MODULE_STOP_TARGET) $(SERVER_LINE_TARGET) $(SWARM_TARGET) $(LOCAL_SERVER_ACTION_TARGET) andruav_parser_local_server_action.o andruav_permission_map_local_server_action.o fake_sv_env_no_parser.o test_local_server_action.o $(SVSHELL_TARGET)
	rm -rf svshell_obj

help:
	@echo "Available targets:"
	@echo "  all            - Build all test executables"
	@echo "  sv-core        - Build the supervisor core test"
	@echo "  sv-package     - Build the package IO + action bridge test"
	@echo "  cap-registry   - Build the capability registry test (P3-02)"
	@echo "  sv-dispatch    - Build the action dispatch test (P3-03)"
	@echo "  run-sv-core    - Build and run the supervisor core test"
	@echo "  run-sv-package - Build and run the package IO test"
	@echo "  run-cap-registry - Build and run the capability registry test"
	@echo "  run-sv-dispatch  - Build and run the action dispatch test"
	@echo "  run-sv-package-file - Build and run the package file restore test"
	@echo "  run-permission-map - Build and run the permission-map test (P4A-01)"
	@echo "  run-ev-bus     - Build and run the fleet event bus test (P4A-04)"
	@echo "  run-ev-facts   - Build and run the fact-sync test (P4F-03)"
	@echo "  run-ev-fleet   - Build and run the fleet clock + roster test (P4A-07)"
	@echo "  run-wm-core    - Build and run the world-model conformance test (P4A-08)"
	@echo "  run-sv-op-control - Build and run the 1094 op-control test (P4A-09)"
	@echo "  run-sv-fences   - Build and run the fence install-plan test (P4A-12)"
	@echo "  run-sv-evidence - Build and run the fact-store test (P4F-02)"
	@echo "  run-expr       - Build and run the DE-EXPR/1 conformance test (P4B-02)"
	@echo "  run-geo-core   - Build and run the geo core conformance test (P4B-03)"
	@echo "  run-de-inst    - Build and run the instantiation conformance test (P4B-04)"
	@echo "  run-alloc      - Build and run the allocation conformance test (P4B-05)"
	@echo "  run-sep        - Build and run the separation conformance test (P4B-07)"
	@echo "  run-sv-journal - Build and run the retained-journal store test (TASK-SG-10)"
	@echo "  run-static-location-policy - Build and run the static-location policy test (TASK-SU-06)"
	@echo "  run-module-stop - Build and run the intentional-stop decision test (GL-0476)"
	@echo "  run-swarm-routing - Build and run the SWARM_MAVLINK routing contract test (GL-0436)"
	@echo "  run-local-server-action - Build and run the LocalServer_ACTION test (GL-0425)"
	@echo "  run-sv-shell   - Build and run the supervisor IO shell harness (MP-0447)"
	@echo "  test           - Build and run all tests"
	@echo "  clean          - Remove built files"
	@echo "  help           - Show this help message"

# header dependencies recorded by -MMD
-include $(wildcard *.d svshell_obj/*.d)
