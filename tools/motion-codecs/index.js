import { parquetWriteBuffer } from "hyparquet-writer";
import { parquetReadObjects, parquetMetadata } from "hyparquet";
import { ZipReader, ZipWriter, BlobWriter, BlobReader, Uint8ArrayReader, Uint8ArrayWriter } from "@zip.js/zip.js/index-native.js";
import { initialize, Module } from "./node_modules/@bokuweb/zstd-wasm/dist/web/module.js";
import { compress } from "./node_modules/@bokuweb/zstd-wasm/dist/web/simple/compress.js";
import wasm from "./node_modules/@bokuweb/zstd-wasm/dist/web/zstd.wasm";

// Bound allocations by the Parquet page size, never by an untrusted frame header.
function decompress(bytes, size) {
  if (!Number.isSafeInteger(size) || size < 0 || size > 64 * 1024 ** 2) throw Error("Invalid Zstd page size");
  const src = Module._malloc(bytes.length), dst = Module._malloc(size);
  try {
    if (!src || !dst) throw Error("Insufficient Zstd memory");
    Module.HEAPU8.set(bytes, src);
    if (Module._ZSTD_decompress(dst, size, src, bytes.length) !== size) throw Error("Invalid Zstd page");
    return Module.HEAPU8.slice(dst, dst + size);
  } finally {
    Module._free(dst);
    Module._free(src);
  }
}
globalThis.MotionCodecs = {
  ready: initialize(async () => wasm), parquetWriteBuffer, parquetReadObjects, parquetMetadata,
  compress, decompress, ZipReader, ZipWriter, BlobWriter, BlobReader, Uint8ArrayReader, Uint8ArrayWriter
};
