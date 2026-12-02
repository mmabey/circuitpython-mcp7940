# Datasheets

The PDFs live in this directory locally but are git-ignored: they're Microchip's copyrighted documents, so this repo
records what to get and how to verify it rather than redistributing them. Download from the product pages and save
under the filenames below.

| Chip     | Document     | Revision | Local filename              | SHA-256 |
| -------- | ------------ | -------- | --------------------------- | ------- |
| MCP7940M | DS20002292   | C (2018) | `MCP7940M_DS20002292C.pdf` | `618ec2c897719bef709130b98ba2dceaf03a613c717d7e6150b2070f14c9ee1d` |
| MCP7940N | DS20005010   | J (2022) | `MCP7940N_DS20005010J.pdf` | `92385d740e31ab2b291be5d2c6a8781674c4ab10ca91b4f83268f85041eada05` |

- MCP7940M: <https://www.microchip.com/en-us/product/MCP7940M>
- MCP7940N: <https://www.microchip.com/en-us/product/MCP7940N>

Verify a download with:

```bash
shasum -a 256 datasheets/*.pdf
```

A newer revision is fine to use, but its checksum won't match. Check its revision history (Appendix A) for changes that
affect the driver, then update this table.
