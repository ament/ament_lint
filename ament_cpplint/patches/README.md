# Local changes to cpplint

`ament_cpplint/cpplint.py` is upstream cpplint 2.0.2 with `ament.patch` applied.
`test/test_cpplint_patch.py` checks that reverting the patch gives the exact upstream file.

To update cpplint, download the new upstream `cpplint.py`, apply the patch with
`patch cpplint.py ament.patch`, and resolve any rejected hunks. Then regenerate the patch:

```
diff -u --label a/cpplint.py --label b/cpplint.py <upstream cpplint.py> ament_cpplint/cpplint.py > patches/ament.patch
```

Finally, update the SHA-256 checksum of the upstream file in the test.
