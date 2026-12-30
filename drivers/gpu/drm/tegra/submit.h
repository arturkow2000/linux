/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2020 NVIDIA Corporation */

#ifndef _TEGRA_DRM_UAPI_SUBMIT_H
#define _TEGRA_DRM_UAPI_SUBMIT_H

struct tegra_drm_used_mapping {
	struct tegra_drm_mapping *mapping;
	u32 flags;
	/* exported or imported when the job was locked, gets its fence */
	bool shared;
};

struct tegra_drm_submit_data {
	struct tegra_drm_used_mapping *used_mappings;
	u32 num_used_mappings;
};

/* The job's syncpoints, with the virtual ones of the file by ID. */
struct tegra_drm_job_syncpts {
	struct host1x *host;
	struct host1x_job *job;
	struct xarray *vsyncpoints;
};

int tegra_drm_job_map_syncpt(struct tegra_drm_job_syncpts *syncpts, u32 *id);

int tegra_drm_fw_validate(struct tegra_drm_client *client, u32 *data, u32 start,
			  u32 words, struct tegra_drm_submit_data *submit,
			  struct tegra_drm_job_syncpts *syncpts, u32 *job_class);

#endif
