# osnma_merkle.py - PC: check a Galileo OSNMA Merkle tree file from the GSC and print the
# values for osnma_setup.py (MERKLE, PUBKEY_*).
#
# The check follows the OSNMA SIS ICD: leaf x(0,i) = SHA-256(NPKT | NPKID | point), with NPKT
# and NPKID 4 bits each (NPKT 1 = ECDSA P-256, 3 = ECDSA P-521); node x(j+1,i) =
# SHA-256(x(j,2i) | x(j,2i+1)). It hashes every public key listed in the tree up to the
# root with the tree nodes in the file and compares the result with the root (j = 4).
# Optionally the key is also compared with an OSNMA_PublicKey_*.xml.
#
# The md5 / .p256 files from the GSC protect the download; this script checks the content.
#
# Usage (normal Python 3, no extra packages):
#   python3 LC29H_ESP32-S3/pc/osnma_merkle.py OSNMA_MerkleTree_<date>.xml [OSNMA_PublicKey_<date>.xml]
import hashlib
import sys
import xml.etree.ElementTree as ET

PK_TYPES = {"ECDSA P-256/SHA-256": 1, "ECDSA P-521/SHA-512": 3}


def _text(node, tag):
    for e in node.iter():
        if e.tag.split("}")[-1] == tag:
            return (e.text or "").strip()
    return None


def _all(root, tag):
    return [e for e in root.iter() if e.tag.split("}")[-1] == tag]


def check(tree_file, pk_file=None):
    root = ET.parse(tree_file).getroot()
    n = int(_text(root, "N") or 16)
    levels = n.bit_length() - 1                       # 16 leaves -> root at j = 4
    nodes = {}
    for t in _all(root, "TreeNode"):
        nodes[(int(_text(t, "j")), int(_text(t, "i")))] = bytes.fromhex(_text(t, "x_ji"))
    top = nodes.get((levels, 0))
    if top is None:
        sys.exit("no root node (j=%d, i=0) in %s" % (levels, tree_file))
    print("Merkle tree  %s" % _text(root, "UID"))
    print("valid from   %s, state %s" % (_text(root, "Begin"), _text(root, "State")))
    print("root         %s" % top.hex().upper())

    good = []
    for pk in _all(root, "PublicKey"):
        i, pkid = int(_text(pk, "i")), int(_text(pk, "PKID"))
        point = bytes.fromhex(_text(pk, "point"))
        npkt = PK_TYPES.get(_text(pk, "PKType"))
        if npkt is None:
            print("PKID %d: unknown key type %s" % (pkid, _text(pk, "PKType")))
            continue
        x = hashlib.sha256(bytes([npkt << 4 | pkid]) + point).digest()
        if (0, i) in nodes and nodes[(0, i)] != x:
            print("PKID %d: leaf %d does not match the tree node" % (pkid, i))
            continue
        k, missing = i, False
        for j in range(levels):
            sib = nodes.get((j, k ^ 1))
            if sib is None:
                print("PKID %d: tree node j=%d i=%d missing" % (pkid, j, k ^ 1))
                missing = True
                break
            x = hashlib.sha256(sib + x if k & 1 else x + sib).digest()
            k >>= 1
        if missing:
            continue
        ok = x == top
        print("PKID %d (leaf %d, %d bytes): %s" % (pkid, i, len(point),
                                                   "verified against the root" if ok else "DOES NOT MATCH the root"))
        if ok:
            good.append((pkid, npkt, point))

    if pk_file:
        p = ET.parse(pk_file).getroot()
        pkid, point = int(_text(p, "PKID")), bytes.fromhex(_text(p, "point"))
        hit = any(g[0] == pkid and g[2] == point for g in good)
        print("%s: PKID %d %s" % (pk_file, pkid, "is the same key" if hit else "is NOT a verified key of this tree"))
        if not hit:
            sys.exit(1)
    if not good:
        sys.exit("no public key verified - do not use this tree")

    h = top.hex().upper()
    pkid, npkt, point = good[-1]
    ph = point.hex().upper()
    print("\nfor osnma_setup.py:")
    print('MERKLE = ("%s", "%s")' % (h[:32], h[32:]))
    print("PUBKEY_ID, PUBKEY_TYPE, PUBKEY_LEN = %d, %d, %d" % (pkid, npkt, len(point)))
    print("PUBKEY = (%s)" % ", ".join('"%s"' % ph[k:k + 32] for k in range(0, len(ph), 32)))


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__ if __doc__ else "usage: osnma_merkle.py tree.xml [publickey.xml]")
    check(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else None)
