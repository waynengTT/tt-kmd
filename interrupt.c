// SPDX-FileCopyrightText: © 2023 Tenstorrent Inc.
// SPDX-License-Identifier: GPL-2.0-only

#include "interrupt.h"

#include <linux/pci.h>
#include <linux/types.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/msi.h>
#include <linux/debugfs.h>
#include <linux/seq_file.h>
#include <linux/uaccess.h>

#include "device.h"
#include "enumerate.h"

// Names for the per-vector IRQs when a device class asks for more than one
// vector. request_irq keeps the pointer, so the strings must be static.
static const char *const msix_irq_names[TT_MAX_IRQ_VECTORS] = {
	TENSTORRENT "-msix0",  TENSTORRENT "-msix1",  TENSTORRENT "-msix2",  TENSTORRENT "-msix3",
	TENSTORRENT "-msix4",  TENSTORRENT "-msix5",  TENSTORRENT "-msix6",  TENSTORRENT "-msix7",
	TENSTORRENT "-msix8",  TENSTORRENT "-msix9",  TENSTORRENT "-msix10", TENSTORRENT "-msix11",
	TENSTORRENT "-msix12", TENSTORRENT "-msix13", TENSTORRENT "-msix14", TENSTORRENT "-msix15",
};

static irqreturn_t irq_handler(int irq, void *device)
{
	struct tenstorrent_device *tt_dev = device;

	if (tt_dev->dev_class->interrupt)
		tt_dev->dev_class->interrupt(tt_dev);

	return IRQ_HANDLED;
}

// Vectors 1..N-1 in multi-vector mode. The kernel counts each one in
// /proc/interrupts, which is all the tests need.
static irqreturn_t irq_vector_handler(int irq, void *device)
{
	return IRQ_HANDLED;
}

static unsigned int wanted_irq_vectors(struct tenstorrent_device *tt_dev)
{
	unsigned int n = 1;

	if (tt_dev->dev_class->irq_vectors)
		n = tt_dev->dev_class->irq_vectors(tt_dev);

	return clamp(n, 1u, (unsigned int)TT_MAX_IRQ_VECTORS);
}

static void free_vector_irqs(struct tenstorrent_device *tt_dev, unsigned int count)
{
	while (count--)
		free_irq(pci_irq_vector(tt_dev->pdev, count), tt_dev);
}

// N > 1: exactly N MSI-X vectors, one IRQ each. Vector 0 keeps the class
// interrupt hook. IRQ_DISABLE_UNLAZY makes disable_irq() set the MSI-X
// vector-control mask bit at once; by default Linux only marks the IRQ
// disabled and masks it when the next interrupt arrives.
static bool enable_msix_vectors(struct tenstorrent_device *tt_dev, unsigned int nvec)
{
	struct pci_dev *pdev = tt_dev->pdev;
	unsigned int i;
	int ret;

	ret = pci_alloc_irq_vectors(pdev, nvec, nvec, PCI_IRQ_MSIX);
	if (ret != nvec) {
		dev_err(&pdev->dev, "%u MSI-X vectors requested, allocation returned %d\n", nvec, ret);
		if (ret > 0)
			pci_free_irq_vectors(pdev);
		return false;
	}

	for (i = 0; i < nvec; i++) {
		int irq = pci_irq_vector(pdev, i);

		irq_set_status_flags(irq, IRQ_DISABLE_UNLAZY);
		ret = request_irq(irq, i == 0 ? irq_handler : irq_vector_handler, 0,
				  msix_irq_names[i], tt_dev);
		if (ret) {
			dev_err(&pdev->dev, "request_irq for MSI-X vector %u (irq %d) failed: %d\n", i, irq, ret);
			free_vector_irqs(tt_dev, i);
			pci_free_irq_vectors(pdev);
			return false;
		}
	}

	tt_dev->irq_vectors = nvec;
	tt_dev->interrupt_enabled = true;
	dev_info(&pdev->dev, "%u MSI-X vectors, irqs %d-%d\n", nvec,
		 pci_irq_vector(pdev, 0), pci_irq_vector(pdev, nvec - 1));
	return true;
}

bool tenstorrent_enable_interrupts(struct tenstorrent_device *tt_dev)
{
	unsigned int nvec = wanted_irq_vectors(tt_dev);

	if (nvec > 1)
		return enable_msix_vectors(tt_dev, nvec);

	if (pci_alloc_irq_vectors(tt_dev->pdev, 1, 1, PCI_IRQ_ALL_TYPES) <= 0)
		goto out_pci_alloc_irq_vectors_failed;

	if (request_irq(pci_irq_vector(tt_dev->pdev, 0), irq_handler,
			IRQF_SHARED, TENSTORRENT, tt_dev) != 0)
		goto out_request_irq_failed;

	tt_dev->irq_vectors = 1;
	tt_dev->interrupt_enabled = true;
	return true;

out_request_irq_failed:
	pci_free_irq_vectors(tt_dev->pdev);
out_pci_alloc_irq_vectors_failed:
	return false;
}

void tenstorrent_disable_interrupts(struct tenstorrent_device *tt_dev)
{
	if (tt_dev->interrupt_enabled) {
		tt_dev->interrupt_enabled = false;
		free_vector_irqs(tt_dev, tt_dev->irq_vectors);
		pci_free_irq_vectors(tt_dev->pdev);
		tt_dev->irq_vectors = 0;
	}
}

// debugfs "msix": debug only, not ABI, and only created in multi-vector mode.
// Read: one line per vector with its IRQ, the kernel's mask/disable state and
// the cached MSI message. Write "mask <k>" / "unmask <k>": disable_irq() /
// enable_irq() on vector k.
static int msix_debugfs_show(struct seq_file *s, void *unused)
{
	struct tenstorrent_device *tt_dev = s->private;
	unsigned int i;

	if (!tt_dev->interrupt_enabled)
		return -ENODEV;

	for (i = 0; i < tt_dev->irq_vectors; i++) {
		int irq = pci_irq_vector(tt_dev->pdev, i);
		struct irq_data *d = irq_get_irq_data(irq);
		struct msi_msg msg = {};

		get_cached_msi_msg(irq, &msg);
		seq_printf(s, "vec %2u irq %3d masked %d disabled %d addr 0x%08x%08x data 0x%08x\n",
			   i, irq, d ? irqd_irq_masked(d) : -1, d ? irqd_irq_disabled(d) : -1,
			   msg.address_hi, msg.address_lo, msg.data);
	}
	return 0;
}

static int msix_debugfs_open(struct inode *inode, struct file *file)
{
	return single_open(file, msix_debugfs_show, inode->i_private);
}

static ssize_t msix_debugfs_write(struct file *file, const char __user *ubuf, size_t len, loff_t *ppos)
{
	struct tenstorrent_device *tt_dev = file_inode(file)->i_private;
	char buf[32], op[8];
	unsigned int vec;
	int irq;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';

	if (sscanf(buf, "%7s %u", op, &vec) != 2)
		return -EINVAL;
	if (!tt_dev->interrupt_enabled || vec >= tt_dev->irq_vectors)
		return -EINVAL;

	irq = pci_irq_vector(tt_dev->pdev, vec);
	if (!strcmp(op, "mask"))
		disable_irq(irq);
	else if (!strcmp(op, "unmask"))
		enable_irq(irq);
	else
		return -EINVAL;

	return len;
}

static const struct file_operations msix_debugfs_fops = {
	.owner = THIS_MODULE,
	.open = msix_debugfs_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
	.write = msix_debugfs_write,
};

void tenstorrent_interrupt_debugfs_init(struct tenstorrent_device *tt_dev)
{
	if (tt_dev->interrupt_enabled && tt_dev->irq_vectors > 1)
		debugfs_create_file("msix", 0600, tt_dev->debugfs_root, tt_dev, &msix_debugfs_fops);
}
