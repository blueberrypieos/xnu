/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
/*
 * Which vdevs make the root pool, when the start disk is known. The caller
 * reads vdev labels, adds them to the list, and imports what is marked as
 * taken when pie_start_pool_next() says so. Include the nvlist functions and
 * the ZPOOL_CONFIG names first. Times are in seconds.
 *
 * A pool is put together from one label, the first. Another vdev is taken
 * only if that pool asks for it: it is a leaf of a top-level vdev that is
 * there, or it belongs to a top-level vdev that the first label counts and
 * that is not there. The start disk's newest label is the first. If its pool
 * lacks nothing, no other disk is looked at. A label counts removed top-level
 * vdevs too, but does not say which they are: a pool that had any is tried
 * before it is taken to lack one. pie_start_pool_learn() then tells which disks
 * it has from the pool's own configuration.
 *
 * PIE_POOL_RETRY after the pool could not be imported, it is tried once more
 * with the start disk alone. The start disk is given up when it is there and
 * has no pool. Otherwise it is given up PIE_POOL_LIMIT after the start, or
 * after its pool could not be imported for the first time. Then the pools on
 * the other disks are tried, each as a whole, and none with a vdev of the
 * start disk.
 *
 * When two disks have the same vdev, nothing tells which one is the pool's.
 * Then all disks are taken, as if the start disk was not known.
 */
#ifndef _PIE_START_POOL_H_
#define _PIE_START_POOL_H_

#include <stddef.h>
#include <stdint.h>

#define PIE_POOL_RETRY 60       /* until the start disk is tried alone */
#define PIE_POOL_LIMIT 300      /* for the start disk; a disk of a server can take 255 for a command */
#define PIE_POOL_GRACE 5        /* for a vdev that the pool lacks */

struct pie_pool_label {
	struct pie_pool_label *next;
	nvlist_t *config;
	nvlist_t *pool;         /* the pool's own configuration, if learned */
	char *path;
	uint64_t media;         /* the number of the disk or partition in the registry */
	int num_labels;
	int own;                /* on the start disk */
	int taken;              /* part of the pool to import */
	int number;             /* counts from 1 */
	int failed;             /* the last label there was when the pool from this one could not be imported */
	int told;               /* for the caller */
};

struct pie_start_pool {
	struct pie_pool_label *labels, *first;
	int64_t end, again, grace;
	int look;               /* the other disks are wanted */
	int lost;               /* the start disk is given up */
	int count;              /* of labels */
	int tried;              /* that count at the last import from the first label */
	int retried, alone;
	int late;               /* end counts from the first failure */
	int twice;              /* two disks have the same vdev */
};

enum { PIE_POOL_WAIT, PIE_POOL_LOOK, PIE_POOL_IMPORT };
enum { PIE_POOL_WHOLE, PIE_POOL_MAYBE, PIE_POOL_LACKS, PIE_POOL_TWICE };

static inline uint64_t
pie_label_number(nvlist_t *config, const char *name)
{
	uint64_t n;
	return nvlist_lookup_uint64(config, name, &n) == 0 ? n : 0;
}

static inline uint64_t
pie_label_top_id(nvlist_t *config)
{
	nvlist_t *tree;
	uint64_t id;
	if (nvlist_lookup_nvlist(config, ZPOOL_CONFIG_VDEV_TREE, &tree) != 0 ||
	    nvlist_lookup_uint64(tree, ZPOOL_CONFIG_ID, &id) != 0) return UINT64_MAX;
	return id;
}

static inline const struct pie_pool_label *
pie_pool_taken(const struct pie_start_pool *p, uint64_t guid)
{
	const struct pie_pool_label *l = p->labels;
	while (l != NULL && (!l->taken || pie_label_number(l->config, ZPOOL_CONFIG_GUID) != guid)) l = l->next;
	return l;
}

/* Whether a leaf of a vdev tree is no disk: a removed one, or a place for one. */
static inline int
pie_tree_no_disk(nvlist_t *leaf)
{
	const char *type;
	return nvlist_lookup_string(leaf, ZPOOL_CONFIG_TYPE, &type) == 0 && (strcmp(type, VDEV_TYPE_INDIRECT) == 0 ||
	    strcmp(type, VDEV_TYPE_HOLE) == 0 || strcmp(type, VDEV_TYPE_MISSING) == 0);
}

/* Whether the tree has a leaf with the GUID, or for GUID 0, a disk that is not taken. */
static inline int
pie_tree_has(const struct pie_start_pool *p, nvlist_t *tree, uint64_t guid)
{
	nvlist_t **child;
	unsigned int n;
	if (nvlist_lookup_nvlist_array(tree, ZPOOL_CONFIG_CHILDREN, &child, &n) != 0) {
		uint64_t leaf = pie_label_number(tree, ZPOOL_CONFIG_GUID);
		return guid != 0 ? leaf == guid : leaf != 0 && !pie_tree_no_disk(tree) && pie_pool_taken(p, leaf) == NULL;
	}
	for (unsigned int i = 0; i < n; i++)
		if (pie_tree_has(p, child[i], guid)) return 1;
	return 0;
}

static inline int
pie_config_has(const struct pie_start_pool *p, nvlist_t *config, uint64_t guid)
{
	nvlist_t *tree;
	return nvlist_lookup_nvlist(config, ZPOOL_CONFIG_VDEV_TREE, &tree) == 0 && pie_tree_has(p, tree, guid);
}

/* Whether the first label counts a top-level vdev with this number, and it is not there. */
static inline int
pie_pool_lacks_top(const struct pie_start_pool *p, uint64_t id)
{
	uint64_t *holes;
	unsigned int n;
	if (id >= pie_label_number(p->first->config, ZPOOL_CONFIG_VDEV_CHILDREN)) return 0;
	if (nvlist_lookup_uint64_array(p->first->config, ZPOOL_CONFIG_HOLE_ARRAY, &holes, &n) == 0)
		for (unsigned int i = 0; i < n; i++)
			if (holes[i] == id) return 0;
	for (const struct pie_pool_label *l = p->labels; l != NULL; l = l->next)
		if (l->taken && pie_label_top_id(l->config) == id) return 0;
	return 1;
}

static inline int
pie_pool_asks(const struct pie_start_pool *p, const struct pie_pool_label *label)
{
	uint64_t guid = pie_label_number(label->config, ZPOOL_CONFIG_GUID);
	uint64_t top = pie_label_number(label->config, ZPOOL_CONFIG_TOP_GUID);
	if (guid == 0 || top == 0 || pie_label_number(label->config, ZPOOL_CONFIG_POOL_GUID) !=
	    pie_label_number(p->first->config, ZPOOL_CONFIG_POOL_GUID) || pie_pool_taken(p, guid) != NULL) return 0;
	if (p->first->pool != NULL) return pie_config_has(p, p->first->pool, guid);
	for (const struct pie_pool_label *l = p->labels; l != NULL; l = l->next)
		if (l->taken && pie_label_number(l->config, ZPOOL_CONFIG_TOP_GUID) == top) return pie_config_has(p, l->config, guid);
	return pie_pool_lacks_top(p, pie_label_top_id(label->config));
}

/* Whether top-level vdevs were removed from the first label's pool. */
static inline int
pie_pool_removed(const struct pie_start_pool *p)
{
	nvlist_t *features;
	return nvlist_lookup_nvlist(p->first->config, ZPOOL_CONFIG_FEATURES_FOR_READ, &features) == 0 &&
	    nvlist_exists(features, "com.delphix:device_removal");
}

/* Whether another disk has the same vdev as this label, both on the start disk or both not. */
static inline int
pie_pool_twice(const struct pie_start_pool *p, const struct pie_pool_label *label)
{
	for (const struct pie_pool_label *l = p->labels; l != NULL; l = l->next)
		if (l != label && l->own == label->own &&
		    pie_label_number(l->config, ZPOOL_CONFIG_GUID) == pie_label_number(label->config, ZPOOL_CONFIG_GUID) &&
		    pie_label_number(l->config, ZPOOL_CONFIG_POOL_GUID) == pie_label_number(label->config, ZPOOL_CONFIG_POOL_GUID)) return 1;
	return 0;
}

/* Mark what belongs to the first label's pool. Return whether that lacks something, may lack it, or has a vdev twice. */
static inline int
pie_pool_assemble(struct pie_start_pool *p)
{
	uint64_t txg = pie_label_number(p->first->config, ZPOOL_CONFIG_POOL_TXG);
	struct pie_pool_label *l, *best;
	int twice = p->first->own && pie_pool_twice(p, p->first);
	for (l = p->labels; l != NULL; l = l->next) l->taken = 0;
	p->first->taken = 1;
	do {
		uint64_t nearest = 0;
		best = NULL;
		for (l = p->labels; l != NULL; l = l->next) {
			if (l->taken || (p->first->own ? p->alone && !l->own : l->own) || !pie_pool_asks(p, l)) continue;
			uint64_t t = pie_label_number(l->config, ZPOOL_CONFIG_POOL_TXG);
			uint64_t apart = t > txg ? t - txg : txg - t;
			if (best == NULL || l->own > best->own || (l->own == best->own && apart < nearest)) {
				best = l;
				nearest = apart;
			}
		}
		if (best != NULL) {
			best->taken = 1;
			twice |= pie_pool_twice(p, best);
		}
	} while (best != NULL);
	if (twice) return PIE_POOL_TWICE;
	if (p->first->pool != NULL) return pie_config_has(p, p->first->pool, 0) ? PIE_POOL_LACKS : PIE_POOL_WHOLE;
	for (l = p->labels; l != NULL; l = l->next)
		if (l->taken && pie_config_has(p, l->config, 0)) return PIE_POOL_LACKS;
	for (uint64_t id = pie_label_number(p->first->config, ZPOOL_CONFIG_VDEV_CHILDREN); id-- > 0;)
		if (pie_pool_lacks_top(p, id)) return pie_pool_removed(p) ? PIE_POOL_MAYBE : PIE_POOL_LACKS;
	return PIE_POOL_WHOLE;
}

/* The start disk's newest label, then the other disks' in their order; not those that failed. */
static inline struct pie_pool_label *
pie_pool_first(const struct pie_start_pool *p)
{
	struct pie_pool_label *first = NULL;
	for (struct pie_pool_label *l = p->labels; l != NULL; l = l->next) {
		if (l->failed || (!l->own && !p->lost)) continue;
		if (first == NULL || l->own > first->own || (l->own && first->own &&
		    pie_label_number(l->config, ZPOOL_CONFIG_POOL_TXG) >
		    pie_label_number(first->config, ZPOOL_CONFIG_POOL_TXG))) first = l;
	}
	return first;
}

static inline void
pie_start_pool_init(struct pie_start_pool *p, int64_t now)
{
	p->labels = p->first = NULL;
	p->end = now + PIE_POOL_LIMIT;
	p->again = p->grace = 0;
	p->look = p->lost = p->count = p->tried = p->retried = p->alone = p->late = p->twice = 0;
}

/* Add a label at the end of the list. */
static inline void
pie_start_pool_add(struct pie_start_pool *p, struct pie_pool_label *label)
{
	struct pie_pool_label **l = &p->labels;
	while (*l != NULL) l = &(*l)->next;
	label->next = NULL;
	label->number = ++p->count;
	label->failed = 0;
	*l = label;
}

/* The newest label that is taken. */
static inline int
pie_pool_newest(const struct pie_start_pool *p)
{
	int newest = 0;
	for (const struct pie_pool_label *l = p->labels; l != NULL; l = l->next)
		if (l->taken && l->number > newest) newest = l->number;
	return newest;
}

/* A pool that failed gets another try when a new label belongs to it. */
static inline void
pie_pool_forgive(struct pie_start_pool *p)
{
	struct pie_pool_label *first = p->first;
	int alone = p->alone;
	p->alone = 0;
	for (struct pie_pool_label *l = p->labels; l != NULL; l = l->next) {
		if (!l->failed || l->failed == p->count) continue;
		p->first = l;
		pie_pool_assemble(p);
		if (pie_pool_newest(p) > l->failed) l->failed = 0;
		else l->failed = p->count;
	}
	p->first = first;
	p->alone = alone;
}

/*
 * To be called with the pool's own configuration, from spa_tryimport(), before
 * the import. If it does not have the disks that are taken, or has another and
 * the other disks were not looked at, keep it and return 1: not to be
 * imported, but asked for again. The import would open a disk by its old path,
 * where a copy may be.
 */
static inline int
pie_start_pool_learn(struct pie_start_pool *p, nvlist_t *config)
{
	int wrong = !p->look && pie_config_has(p, config, 0);
	if (p->twice || p->first->pool != NULL || !pie_pool_removed(p)) return 0;
	for (const struct pie_pool_label *l = p->labels; l != NULL; l = l->next)
		if (l->taken && !pie_config_has(p, config, pie_label_number(l->config, ZPOOL_CONFIG_GUID))) wrong = 1;
	if (!wrong || nvlist_dup(config, &p->first->pool, 0) != 0) return 0;
	p->tried = 0;
	return 1;
}

/* While what is taken is imported: whether an open disk is none of that. */
static inline int
pie_start_pool_refuses(const struct pie_start_pool *p, uint64_t media)
{
	for (const struct pie_pool_label *l = p->labels; l != NULL; l = l->next)
		if (l->taken && l->media == media) return 0;
	return !p->twice;
}

/*
 * What to do now that the labels of all wanted disks are read: wait for a
 * disk or for time to pass, read the other disks' labels too, or import what
 * is taken. To be called again after an import only if that failed. settled
 * is whether all of the start disk is known.
 */
static inline int
pie_start_pool_next(struct pie_start_pool *p, int64_t now, int settled)
{
	struct pie_pool_label *l, *first;
	if (!p->twice) pie_pool_forgive(p);
	for (;;) {
		if (p->twice) {
			if (!p->look) {
				p->look = 1;
				return PIE_POOL_LOOK;
			}
			if (p->tried == p->count) return PIE_POOL_WAIT;
			for (l = p->labels; l != NULL; l = l->next) l->taken = 1;
			p->tried = p->count;
			return PIE_POOL_IMPORT;
		}
		first = pie_pool_first(p);
		if (first == NULL && !p->lost) {
			for (l = p->labels; l != NULL && !l->own; l = l->next) ;
			if ((l != NULL || !settled) && now < p->end) return PIE_POOL_WAIT;
			p->lost = 1;
			if (!p->look) {
				p->look = 1;
				return PIE_POOL_LOOK;
			}
			continue;
		}
		if (first == NULL) return PIE_POOL_WAIT;
		if (first != p->first) {
			p->first = first;
			p->tried = p->retried = p->alone = 0;
		}
		int lacks = pie_pool_assemble(p);
		if (lacks == PIE_POOL_TWICE) {
			p->twice = 1;
			p->tried = 0;
			continue;
		}
		if (!p->look && (lacks == PIE_POOL_LACKS || (lacks == PIE_POOL_MAYBE && p->tried))) {
			if (!settled && now < p->end) return PIE_POOL_WAIT;
			p->look = 1;
			p->grace = now + PIE_POOL_GRACE;
			return PIE_POOL_LOOK;
		}
		if (lacks == PIE_POOL_LACKS && first->own && !p->alone && now < p->grace) return PIE_POOL_WAIT;
		if (!p->tried || (!p->alone && pie_pool_newest(p) > p->tried)) {
			p->tried = p->count;
			return PIE_POOL_IMPORT;
		}
		if (first->own && !p->lost) {
			if (!p->retried) {
				p->retried = 1;
				p->again = now + PIE_POOL_RETRY;
				if (!p->late) p->end = now + PIE_POOL_LIMIT;
				p->late = 1;
			}
			if (now < p->again) return PIE_POOL_WAIT;
			if (!p->alone) {
				p->alone = 1;
				p->tried = 0;
				continue;
			}
		}
		first->failed = p->count;
		p->first = NULL;
	}
}

#endif
