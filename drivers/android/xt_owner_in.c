// SPDX-License-Identifier: GPL-2.0
/*
 * Netfilter match "owner" that also works for incoming packets
 *
 * Android 9 counts and filters traffic by app with this match, in the INPUT
 * and PREROUTING chains too.  Android kernels up to 4.14 had it as a part of
 * xt_qtaguid; mainline's xt_owner takes outgoing packets only, and Android 9
 * then gets none of its rules in.  An incoming packet seldom knows its socket
 * yet, so look it up the way xt_socket does.
 *
 * Use this or mainline's: both have the same name and revision.
 */
#include <linux/cred.h>
#include <linux/file.h>
#include <linux/module.h>
#include <linux/netfilter/x_tables.h>
#include <linux/netfilter/xt_owner.h>
#include <linux/skbuff.h>

#include <net/inet_sock.h>
#include <net/netfilter/nf_socket.h>
#include <net/sock.h>

static int owner_in_check(const struct xt_mtchk_param *par)
{
	const struct xt_owner_match_info *info = par->matchinfo;
	struct user_namespace *ns = par->net->user_ns;

	if ((info->match & (XT_OWNER_UID | XT_OWNER_GID)) &&
	    current_user_ns() != ns)
		return -EINVAL;
	if ((info->match & XT_OWNER_UID) &&
	    (!uid_valid(make_kuid(ns, info->uid_min)) ||
	     !uid_valid(make_kuid(ns, info->uid_max)) ||
	     info->uid_max < info->uid_min))
		return -EINVAL;
	if ((info->match & XT_OWNER_GID) &&
	    (!gid_valid(make_kgid(ns, info->gid_min)) ||
	     !gid_valid(make_kgid(ns, info->gid_max)) ||
	     info->gid_max < info->gid_min))
		return -EINVAL;
	return 0;
}

static struct sock *owner_in_lookup(const struct sk_buff *skb,
				    const struct xt_action_param *par)
{
	if (xt_family(par) == NFPROTO_IPV4)
		return nf_sk_lookup_slow_v4(xt_net(par), skb, xt_in(par));
#if IS_ENABLED(CONFIG_IP6_NF_IPTABLES)
	if (xt_family(par) == NFPROTO_IPV6)
		return nf_sk_lookup_slow_v6(xt_net(par), skb, xt_in(par));
#endif
	return NULL;
}

static bool owner_in_gid(const struct xt_owner_match_info *info,
			 struct user_namespace *ns, const struct cred *cred)
{
	kgid_t min = make_kgid(ns, info->gid_min);
	kgid_t max = make_kgid(ns, info->gid_max);
	const struct group_info *gi = cred->group_info;
	int i;

	if (gid_gte(cred->fsgid, min) && gid_lte(cred->fsgid, max))
		return true;
	if (!(info->match & XT_OWNER_SUPPL_GROUPS) || !gi)
		return false;
	for (i = 0; i < gi->ngroups; i++)
		if (gid_gte(gi->gid[i], min) && gid_lte(gi->gid[i], max))
			return true;
	return false;
}

/* sk_callback_lock is held, so the socket keeps its file */
static bool owner_in_match_sock(const struct xt_owner_match_info *info,
				struct user_namespace *ns,
				const struct socket *socket)
{
	const struct cred *cred;

	if (info->match & info->invert & XT_OWNER_SOCKET)
		return false;		/* wanted packets without one */
	if (!socket->file)
		return !((info->match ^ info->invert) &
			 (XT_OWNER_UID | XT_OWNER_GID));

	cred = socket->file->f_cred;
	if (info->match & XT_OWNER_UID) {
		bool match = uid_gte(cred->fsuid, make_kuid(ns, info->uid_min)) &&
			     uid_lte(cred->fsuid, make_kuid(ns, info->uid_max));

		if (match == !!(info->invert & XT_OWNER_UID))
			return false;
	}
	if ((info->match & XT_OWNER_GID) &&
	    owner_in_gid(info, ns, cred) == !!(info->invert & XT_OWNER_GID))
		return false;
	return true;
}

static bool owner_in_match(const struct sk_buff *skb,
			   struct xt_action_param *par)
{
	const struct xt_owner_match_info *info = par->matchinfo;
	bool ret = !(info->match ^ info->invert);	/* without a socket */
	struct net *net = xt_net(par);
	struct sock *found = NULL;
	struct sock *sk = skb->sk;

	if (!sk && (xt_hooknum(par) == NF_INET_PRE_ROUTING ||
		    xt_hooknum(par) == NF_INET_LOCAL_IN))
		sk = found = owner_in_lookup(skb, par);

	/* a connection that is being opened belongs to who listens */
	if (sk && sk->sk_state == TCP_NEW_SYN_RECV)
		sk = inet_reqsk(sk)->rsk_listener;

	/* a closed one that waits has no owner any more */
	if (sk && sk_fullsock(sk) && net_eq(net, sock_net(sk))) {
		read_lock_bh(&sk->sk_callback_lock);
		if (sk->sk_socket)
			ret = owner_in_match_sock(info, net->user_ns,
						  sk->sk_socket);
		read_unlock_bh(&sk->sk_callback_lock);
	}
	if (found)
		sock_gen_put(found);
	return ret;
}

static struct xt_match owner_in_reg __read_mostly = {
	.name		= "owner",
	.revision	= 1,
	.family		= NFPROTO_UNSPEC,
	.checkentry	= owner_in_check,
	.match		= owner_in_match,
	.matchsize	= sizeof(struct xt_owner_match_info),
	.hooks		= BIT(NF_INET_PRE_ROUTING) | BIT(NF_INET_LOCAL_IN) |
			  BIT(NF_INET_LOCAL_OUT) | BIT(NF_INET_POST_ROUTING),
	.me		= THIS_MODULE,
};

static int __init owner_in_init(void)
{
	return xt_register_match(&owner_in_reg);
}
late_initcall(owner_in_init);	/* drivers start before net */

static void __exit owner_in_exit(void)
{
	xt_unregister_match(&owner_in_reg);
}
module_exit(owner_in_exit);

MODULE_DESCRIPTION("Netfilter match for the owner of incoming packets too");
MODULE_LICENSE("GPL");
MODULE_ALIAS("ipt_owner");
MODULE_ALIAS("ip6t_owner");
