/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/kauth.h>
#include <sys/proc.h>
#include <sys/proc_internal.h>
#include <sys/mount.h>
#include <sys/stat.h>
#include <sys/vnode.h>
#include <sys/namei.h>
#include <sys/sysctl.h>
#include <sys/codesign.h>
#include <sys/ubc.h>
#include <kern/cs_blobs.h>
#include <kern/locks.h>
#include <kern/kalloc.h>
#include <kern/startup.h>
#include <kern/qsort.h>
#include <libkern/libkern.h>
#include <security/mac.h>
#include <security/mac_framework.h>
#include <security/mac_policy.h>

#define PIE_TRUST_MAX 16384

extern bool amfi_builtin_xml_has_true(const char *xml, size_t len, const char *key);
bool pie_trust_proc_entitlement(proc_t p, const char *name);

static LCK_GRP_DECLARE(pie_trust_grp, "pie_trust");
static LCK_RW_DECLARE(pie_trust_lock, &pie_trust_grp);
static uint8_t *pie_trust_set;
static size_t pie_trust_size;
static uint32_t pie_trust_count;

static int
pie_trust_compare(const void *a, const void *b)
{
	return memcmp(a, b, CS_CDHASH_LEN);
}

static bool
pie_trust_cdhash(const uint8_t *cdhash)
{
	uint32_t lo = 0, hi;
	bool found = false;

	lck_rw_lock_shared(&pie_trust_lock);
	hi = pie_trust_count;
	while (lo < hi) {
		uint32_t mid = lo + (hi - lo) / 2;
		int c = memcmp(cdhash, pie_trust_set + (size_t)mid * CS_CDHASH_LEN, CS_CDHASH_LEN);
		if (c == 0) {
			found = true;
			break;
		}
		if (c < 0) {
			hi = mid;
		} else {
			lo = mid + 1;
		}
	}
	lck_rw_unlock_shared(&pie_trust_lock);
	return found;
}

static bool
pie_trust_blob(struct cs_blob *blob)
{
	void *entitlements = NULL;
	size_t len = 0;

	if (blob == NULL || (csblob_get_flags(blob) & CS_VALID) == 0 ||
	    csblob_get_hashtype(blob) != CS_HASHTYPE_SHA256) {
		return false;
	}
	if (csblob_get_entitlements(blob, &entitlements, &len) != 0 || entitlements == NULL) {
		return false;
	}
	return pie_trust_cdhash(csblob_get_cdhash(blob));
}

bool
pie_trust_proc_entitlement(proc_t p, const char *name)
{
	struct cs_blob *blob;
	void *entitlements = NULL;
	size_t len = 0;

	if ((proc_getcsflags(p) & (CS_VALID | CS_SIGNED | CS_DEBUGGED)) != (CS_VALID | CS_SIGNED) ||
	    (p->p_lflag & P_LTRACED) != 0) {
		return false;
	}
	blob = csproc_get_blob(p);
	if (!pie_trust_blob(blob)) {
		return false;
	}
	if (csblob_get_entitlements(blob, &entitlements, &len) != 0 || len <= sizeof(CS_GenericBlob)) {
		return false;
	}
	return amfi_builtin_xml_has_true((const char *)entitlements + sizeof(CS_GenericBlob),
	           len - sizeof(CS_GenericBlob), name);
}

static int
sysctl_pie_trust_cache SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	uint8_t *set = NULL, *old;
	size_t len, size = 0, old_size;
	uint32_t count = 0;
	int error;

	if (req->newptr == USER_ADDR_NULL) {
		lck_rw_lock_shared(&pie_trust_lock);
		len = (size_t)pie_trust_count * CS_CDHASH_LEN;
		if (req->oldptr == USER_ADDR_NULL || len == 0) {
			lck_rw_unlock_shared(&pie_trust_lock);
			return SYSCTL_OUT(req, NULL, len);
		}
		set = kalloc_data(len, Z_WAITOK);
		if (set == NULL) {
			lck_rw_unlock_shared(&pie_trust_lock);
			return ENOMEM;
		}
		memcpy(set, pie_trust_set, len);
		lck_rw_unlock_shared(&pie_trust_lock);
		error = SYSCTL_OUT(req, set, len);
		kfree_data(set, len);
		return error;
	}

	if (!kauth_cred_issuser(kauth_cred_get())) {
		return EPERM;
	}
	if (req->newlen < sizeof(count)) {
		return EINVAL;
	}
	error = SYSCTL_IN(req, &count, sizeof(count));
	if (error != 0) {
		return error;
	}
	len = req->newlen - sizeof(count);
	if (count > PIE_TRUST_MAX || len != (size_t)count * CS_CDHASH_LEN) {
		return EINVAL;
	}
	count = 0;
	if (len > 0) {
		set = kalloc_data(len, Z_WAITOK);
		if (set == NULL) {
			return ENOMEM;
		}
		size = len;
		error = SYSCTL_IN(req, set, len);
		if (error != 0) {
			kfree_data(set, size);
			return error;
		}
		qsort(set, len / CS_CDHASH_LEN, CS_CDHASH_LEN, pie_trust_compare);
		for (size_t i = 0; i < len / CS_CDHASH_LEN; i++) {
			if (count > 0 && memcmp(set + (size_t)(count - 1) * CS_CDHASH_LEN,
			    set + i * CS_CDHASH_LEN, CS_CDHASH_LEN) == 0) {
				continue;
			}
			memmove(set + (size_t)count * CS_CDHASH_LEN, set + i * CS_CDHASH_LEN, CS_CDHASH_LEN);
			count++;
		}
	}

	lck_rw_lock_exclusive(&pie_trust_lock);
	old = pie_trust_set;
	old_size = pie_trust_size;
	pie_trust_set = set;
	pie_trust_size = size;
	pie_trust_count = count;
	lck_rw_unlock_exclusive(&pie_trust_lock);
	if (old != NULL) {
		kfree_data(old, old_size);
	}
	return 0;
}

SYSCTL_DECL(_security_codesigning);
SYSCTL_PROC(_security_codesigning, OID_AUTO, pie_trust_cache,
    CTLTYPE_OPAQUE | CTLFLAG_RW | CTLFLAG_LOCKED,
    0, 0, sysctl_pie_trust_cache, "S", "the SHA-256 cdhashes whose entitlements are honoured");

#if CONFIG_MACF

static bool
pie_trust_vnode(struct vnode *vp)
{
	struct vnode_attr va;
	mount_t mp = vnode_mount(vp);
	bool acl, ok;

	if (mp == NULL || (vfs_flags(mp) & (MNT_ROOTFS | MNT_IGNORE_OWNERSHIP)) != MNT_ROOTFS) {
		return false;
	}
	acl = vfs_extendedsecurity(mp) != 0;
	VATTR_INIT(&va);
	VATTR_WANTED(&va, va_uid);
	VATTR_WANTED(&va, va_mode);
	if (acl) {
		VATTR_WANTED(&va, va_acl);
	}
	if (vnode_getattr(vp, &va, vfs_context_current()) != 0) {
		return false;
	}
	ok = VATTR_IS_SUPPORTED(&va, va_uid) && VATTR_IS_SUPPORTED(&va, va_mode) &&
	    va.va_uid == 0 && (va.va_mode & (S_IWGRP | S_IWOTH)) == 0;
	if (acl) {
		if (!VATTR_IS_SUPPORTED(&va, va_acl)) {
			ok = false;
		} else if (va.va_acl != NULL) {
			if (va.va_acl->acl_entrycount != 0 && va.va_acl->acl_entrycount != KAUTH_FILESEC_NOACL) {
				ok = false;
			}
			kauth_acl_free(va.va_acl);
		}
	}
	return ok;
}

static bool
pie_trust_exec(struct proc *p, struct vnode *vp, off_t offset)
{
	proc_t self = current_proc();

	if ((p->p_lflag & P_LTRACED) != 0 || (p->p_flag & P_DISABLE_ASLR) != 0 ||
	    (self != PROC_NULL && proc_pid(self) == proc_pid(p) && (self->p_lflag & P_LTRACED) != 0)) {
		return false;
	}
	return pie_trust_vnode(vp) && pie_trust_blob(ubc_cs_blob_get(vp, -1, -1, offset));
}

static int
pie_trust_cred_check_label_update_execve(kauth_cred_t old __unused, struct vnode *vp, off_t offset,
    struct vnode *scriptvp __unused, struct label *vnodelabel __unused,
    struct label *scriptvnodelabel __unused, struct label *execlabel __unused,
    struct proc *p, void *macpolicyattr __unused, size_t macpolicyattrlen __unused)
{
	return pie_trust_exec(p, vp, offset) ? 1 : 0;
}

static int
pie_trust_cred_label_update_execve(kauth_cred_t old_cred __unused, kauth_cred_t new_cred __unused,
    struct proc *p, struct vnode *vp, off_t offset, struct vnode *scriptvp __unused,
    struct label *vnodelabel __unused, struct label *scriptvnodelabel __unused,
    struct label *execlabel __unused, u_int *csflags, void *macpolicyattr __unused,
    size_t macpolicyattrlen __unused, int *disjointp)
{
	if (pie_trust_exec(p, vp, offset)) {
		*csflags |= CS_SIGNED | CS_HARD | CS_KILL | CS_RESTRICT;
		*disjointp = 1;
	}
	return 0;
}

static void
pie_trust_proc_notify_exec_complete(struct proc *p)
{
	proc_lock(p);
	if ((p->p_lflag & P_LTRACED) != 0 && (proc_getcsflags(p) & CS_SIGNED) != 0) {
		proc_csflags_set(p, CS_DEBUGGED);
	}
	proc_unlock(p);
}

static int
pie_trust_check_exception_port(kauth_cred_t cred, struct proc_ident *pident)
{
	proc_t target;
	int error = 0;

	if (kauth_cred_issuser(cred)) {
		return 0;
	}
	target = proc_find_ident(pident);
	if (target == PROC_NULL) {
		return ESRCH;
	}
	if (proc_issetugid(target)) {
		error = EPERM;
	}
	proc_rele(target);
	return error;
}

static int
pie_trust_proc_check_set_task_exception_port(kauth_cred_t cred, struct proc_ident *pident,
    unsigned int exception __unused, int new_behavior __unused)
{
	return pie_trust_check_exception_port(cred, pident);
}

static int
pie_trust_proc_check_set_thread_exception_port(kauth_cred_t cred, struct proc_ident *pident,
    unsigned int exception __unused, int new_behavior __unused)
{
	return pie_trust_check_exception_port(cred, pident);
}

static int
pie_trust_vnode_check_link(kauth_cred_t cred, struct vnode *dvp __unused, struct label *dlabel __unused,
    struct vnode *vp, struct label *label __unused, struct componentname *cnp __unused)
{
	struct vnode_attr va;
	int error;

	if (kauth_cred_issuser(cred)) {
		return 0;
	}
	VATTR_INIT(&va);
	VATTR_WANTED(&va, va_uid);
	error = vnode_getattr(vp, &va, vfs_context_current());
	if (error != 0) {
		return error;
	}
	if (!VATTR_IS_SUPPORTED(&va, va_uid) || va.va_uid != kauth_cred_getuid(cred)) {
		return EPERM;
	}
	return 0;
}

SECURITY_READ_ONLY_EARLY(static struct mac_policy_ops) pie_trust_ops = {
	.mpo_cred_check_label_update_execve = pie_trust_cred_check_label_update_execve,
	.mpo_cred_label_update_execve = pie_trust_cred_label_update_execve,
	.mpo_proc_check_set_task_exception_port = pie_trust_proc_check_set_task_exception_port,
	.mpo_proc_check_set_thread_exception_port = pie_trust_proc_check_set_thread_exception_port,
	.mpo_proc_notify_exec_complete = pie_trust_proc_notify_exec_complete,
	.mpo_vnode_check_link = pie_trust_vnode_check_link,
};

SECURITY_READ_ONLY_LATE(static struct mac_policy_conf) pie_trust_conf = {
	.mpc_name = "PIETrust",
	.mpc_fullname = "PIE trust cache",
	.mpc_ops = &pie_trust_ops,
	.mpc_loadtime_flags = 0,
	.mpc_runtime_flags = 0,
};

SECURITY_READ_ONLY_LATE(static mac_policy_handle_t) pie_trust_handle;

__startup_func
static void
pie_trust_init(void)
{
	if (mac_policy_register(&pie_trust_conf, &pie_trust_handle, NULL) != 0) {
		panic("pie_trust: the MAC policy did not register");
	}
}
STARTUP(SYSCTL, STARTUP_RANK_LAST, pie_trust_init);

#endif
