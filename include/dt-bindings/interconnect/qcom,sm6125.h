/* SPDX-License-Identifier: GPL-2.0-only OR BSD-2-Clause */
/*
 * Qualcomm SM6125 (trinket) interconnect IDs
 *
 * Derived from the downstream trinket-bus.dtsi topology.
 */

#ifndef __DT_BINDINGS_INTERCONNECT_QCOM_SM6125_H
#define __DT_BINDINGS_INTERCONNECT_QCOM_SM6125_H

/* BIMC */
#define MASTER_AMPSS_M0				0
#define MASTER_SNOC_BIMC_RT			1
#define MASTER_SNOC_BIMC_NRT			2
#define MASTER_SNOC_BIMC			3
#define MASTER_GPU_CDSP_PROC			4
#define MASTER_TCU_0				5
#define SLAVE_EBI_CH0				6
#define SLAVE_BIMC_SNOC				7

/* CNOC (config_noc) */
#define MASTER_SNOC_CNOC			0
#define SLAVE_BIMC_CFG				1
#define SLAVE_CAMERA_NRT_THROTTLE_CFG		2
#define SLAVE_CAMERA_RT_THROTTLE_CFG		3
#define SLAVE_CAMERA_CFG			4
#define SLAVE_CDSP_THROTTLE_CFG			5
#define SLAVE_CLK_CTL				6
#define SLAVE_CRYPTO_0_CFG			7
#define SLAVE_DISPLAY_THROTTLE_CFG		8
#define SLAVE_GPU_CFG				9
#define SLAVE_IMEM_CFG				10
#define SLAVE_IPA_CFG				11
#define SLAVE_LPASS				12
#define SLAVE_MESSAGE_RAM			13
#define SLAVE_PDM				14
#define SLAVE_PIMEM_CFG				15
#define SLAVE_PMIC_ARB				16
#define SLAVE_PRNG				17
#define SLAVE_QDSS_CFG				18
#define SLAVE_QM_CFG				19
#define SLAVE_QM_MPU_CFG			20
#define SLAVE_QUP_0				21
#define SLAVE_QUP_1				22
#define SLAVE_SDCC_1				23
#define SLAVE_SDCC_2				24
#define SLAVE_SNOC_CFG				25
#define SLAVE_TCSR				26
#define SLAVE_TLMM_EAST				27
#define SLAVE_TLMM_SOUTH			28
#define SLAVE_TLMM_WEST				29
#define SLAVE_UFS_MEM_CFG			30
#define SLAVE_USB3				31
#define SLAVE_VENUS_CFG				32
#define SLAVE_VENUS_THROTTLE_CFG		33
#define SLAVE_VSENSE_CTRL_CFG			34
#define SLAVE_SERVICE_CNOC			35

/* SNOC (sys_noc) */
#define MASTER_CRYPTO_CORE0			0
#define MASTER_SNOC_CFG				1
#define MASTER_ANOC_SNOC			2
#define MASTER_BIMC_SNOC			3
#define MASTER_PIMEM				4
#define MASTER_QDSS_BAM				5
#define MASTER_QUP_0				6
#define MASTER_QUP_1				7
#define MASTER_SPDM				8
#define MASTER_IPA				9
#define MASTER_QDSS_DAP				10
#define MASTER_QDSS_ETR				11
#define MASTER_SDCC_1				12
#define MASTER_SDCC_2				13
#define MASTER_UFS_MEM				14
#define MASTER_USB3				15
#define MASTER_GRAPHICS_3D_PORT1		16
#define SLAVE_APPSS				17
#define SLAVE_SNOC_CNOC				18
#define SLAVE_OCIMEM				19
#define SLAVE_PIMEM				20
#define SLAVE_SNOC_BIMC				21
#define SLAVE_SERVICE_SNOC			22
#define SLAVE_QDSS_STM				23
#define SLAVE_TCU				24
#define SLAVE_ANOC_SNOC				25

/* QUP Virtual */
#define MASTER_QUP_CORE_0			0
#define MASTER_QUP_CORE_1			1
#define SLAVE_QUP_CORE_0			2
#define SLAVE_QUP_CORE_1			3

/* MMRT Virtual */
#define MASTER_MDP_PORT0			0
#define MASTER_VFE0				1
#define SLAVE_SNOC_BIMC_RT			2

/* MMNRT Virtual */
#define MASTER_CPP				0
#define MASTER_JPEG				1
#define MASTER_VIDEO_P0				2
#define MASTER_VIDEO_PROC			3
#define SLAVE_SNOC_BIMC_NRT			4

/* GPU Virtual */
#define MASTER_GRAPHICS_3D			0
#define SLAVE_GPU_CDSP_BIMC			1

#endif
