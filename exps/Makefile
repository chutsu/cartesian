MKFILE_PATH := $(abspath $(lastword $(MAKEFILE_LIST)))
MKFILE_DIR := $(patsubst %/,%,$(dir $(MKFILE_PATH)))
ROOT_DIR := $(patsubst %/,%,$(dir $(MKFILE_DIR)))
BUILD_DIR := $(ROOT_DIR)/build
PREFIX := $(ROOT_DIR)/deps
OUT_DIR := $(MKFILE_DIR)/output
NUM_PROCS := $(shell expr `nproc` / 2)
EXPS := exp_calib_target_detector exp_calib_camera exp_calib_camera_imu \
	exp_solve_pnp

EXP_CALIB_TARGET_DETECTOR_DIR := $(MKFILE_DIR)/exp_calib_target_detector
EXP_CALIB_TARGET_DETECTOR_CONFIG := $(EXP_CALIB_TARGET_DETECTOR_DIR)/config.yaml
EXP_CALIB_TARGET_DETECTOR_REPORT := $(EXP_CALIB_TARGET_DETECTOR_DIR)

EXP_CALIB_CAMERA_DIR := $(MKFILE_DIR)/exp_calib_camera
EXP_CALIB_CAMERA_CONFIG := $(EXP_CALIB_CAMERA_DIR)/config.yaml
EXP_CALIB_CAMERA_REPORT := $(EXP_CALIB_CAMERA_DIR)

EXP_CALIB_CAMERA_IMU_DIR := $(MKFILE_DIR)/exp_calib_camera_imu
EXP_CALIB_CAMERA_IMU_CONFIG := $(EXP_CALIB_CAMERA_IMU_DIR)/config.yaml
EXP_CALIB_CAMERA_IMU_REPORT := $(EXP_CALIB_CAMERA_IMU_DIR)

EXP_SOLVE_PNP_DIR := $(MKFILE_DIR)/exp_solve_pnp
EXP_SOLVE_PNP_CONFIG := $(EXP_SOLVE_PNP_DIR)/config.yaml
EXP_SOLVE_PNP_REPORT := $(EXP_SOLVE_PNP_DIR)

EXP_CALIB_CAMERA_LIDAR_DIR := $(MKFILE_DIR)/exp_calib_camera_lidar
EXP_CALIB_CAMERA_LIDAR_CONFIG := $(EXP_CALIB_CAMERA_LIDAR_DIR)/config.yaml
EXP_CALIB_CAMERA_LIDAR_REPORT := $(EXP_CALIB_CAMERA_LIDAR_DIR)

.PHONY: help
help:
	@echo "\033[1;34m[make targets]:\033[0m"
	@grep -E '^[a-zA-Z_-]+:.*?## .*$$' $(MAKEFILE_LIST) \
		| awk 'BEGIN {FS = ":.*?## "}; \
		{printf "\033[1;36m%-28s\033[0m%s\n", $$1, $$2}'

.PHONY: build
build: ## Build the experiments
	@mkdir -p $(BUILD_DIR)
	@cd $(BUILD_DIR) \
		&& cmake \
			-DCMAKE_BUILD_TYPE=Release \
			-DCMAKE_PREFIX_PATH=$(PREFIX) \
			-DCMAKE_LIBRARY_PATH=$(PREFIX)/lib \
			.. \
		&& make -j$(NUM_PROCS) $(EXPS) exp_calib_camera_lidar

.PHONY: exp_calib_target_detector
exp_calib_target_detector: build ## Run the detector experiment and its report
	@mkdir -p $(OUT_DIR)
	@cd $(OUT_DIR) && $(BUILD_DIR)/exp_calib_target_detector \
		$(EXP_CALIB_TARGET_DETECTOR_CONFIG)
	@python3 $(EXP_CALIB_TARGET_DETECTOR_DIR)/make_report.py \
		$(OUT_DIR)/exp_calib_target_detector_output \
		$(EXP_CALIB_TARGET_DETECTOR_CONFIG) \
		$(EXP_CALIB_TARGET_DETECTOR_REPORT)

.PHONY: exp_calib_camera
exp_calib_camera: build ## Run the camera calibration experiment and generate its report
	@mkdir -p $(OUT_DIR)
	@cd $(OUT_DIR) && $(BUILD_DIR)/exp_calib_camera $(EXP_CALIB_CAMERA_CONFIG)
	@python3 $(EXP_CALIB_CAMERA_DIR)/make_report.py \
		$(OUT_DIR)/exp_calib_camera_output \
		$(EXP_CALIB_CAMERA_CONFIG) \
		$(EXP_CALIB_CAMERA_REPORT)

.PHONY: exp_calib_camera_imu
exp_calib_camera_imu: build ## Run the camera-IMU time delay benchmark and generate its report
	@mkdir -p $(OUT_DIR)
	@cd $(OUT_DIR) && $(BUILD_DIR)/exp_calib_camera_imu $(EXP_CALIB_CAMERA_IMU_CONFIG)
	@python3 $(EXP_CALIB_CAMERA_IMU_DIR)/make_report.py \
		$(OUT_DIR)/exp_calib_camera_imu_output \
		$(EXP_CALIB_CAMERA_IMU_CONFIG) \
		$(EXP_CALIB_CAMERA_IMU_REPORT)

.PHONY: exp_solve_pnp
exp_solve_pnp: build ## Compare the methods of SolvePnp and generate its report
	@mkdir -p $(OUT_DIR)
	@cd $(OUT_DIR) && $(BUILD_DIR)/exp_solve_pnp $(EXP_SOLVE_PNP_CONFIG)
	@python3 $(EXP_SOLVE_PNP_DIR)/make_report.py \
		$(OUT_DIR)/exp_solve_pnp_output \
		$(EXP_SOLVE_PNP_CONFIG) \
		$(EXP_SOLVE_PNP_REPORT)

.PHONY: exp_calib_camera_lidar
exp_calib_camera_lidar: build ## Camera-LiDAR on the real datasets and its report
	@mkdir -p $(OUT_DIR)
	@cd $(OUT_DIR) && $(BUILD_DIR)/exp_calib_camera_lidar \
		$(EXP_CALIB_CAMERA_LIDAR_CONFIG)
	@python3 $(EXP_CALIB_CAMERA_LIDAR_DIR)/make_report.py \
		$(OUT_DIR)/exp_calib_camera_lidar_output \
		$(EXP_CALIB_CAMERA_LIDAR_CONFIG) \
		$(EXP_CALIB_CAMERA_LIDAR_REPORT)

.PHONY: all
all: $(EXPS) ## Run the simulation experiments

.PHONY: clean
clean: ## Remove experiment outputs (reports are kept)
	@rm -rf $(OUT_DIR)
