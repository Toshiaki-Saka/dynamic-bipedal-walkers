#pragma once
// mat_writer.hpp
// Minimal MAT-file v5 writer (uncompressed, little-endian, real double matrices).

#include <cstdint>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

class MatWriter {
public:
    // Open file for writing.  Returns a writer whose is_open() reflects success.
    explicit MatWriter(const std::string& path)
        : file_(path, std::ios::binary)
    {
        if (!file_.is_open()) return;
        write_header();
    }

    bool is_open() const { return file_.is_open(); }

    // Write an M×N double matrix stored in ROW-MAJOR order (C order).
    // MAT-file format stores arrays in column-major order, so we transpose here.
    void write_matrix(const std::string& name,
                      const double*      data,
                      int                rows,
                      int                cols)
    {
        // ---- sizes ---------------------------------------------------
        const int name_bytes   = static_cast<int>(name.size());
        const int name_padded  = pad8(name_bytes);        // padded to 8-byte boundary
        const int data_bytes   = rows * cols * 8;
        const int data_padded  = pad8(data_bytes);

        // Each sub-element occupies: 8-byte tag + padded data.
        //   Array flags  : 8 + 8  = 16
        //   Dimensions   : 8 + 8  = 16
        //   Name         : 8 + name_padded
        //   Real data    : 8 + data_padded
        const int total = 16 + 16 + (8 + name_padded) + (8 + data_padded);

        // ---- outer miMATRIX tag (type=14) ----------------------------
        write_u32(14);
        write_u32(static_cast<uint32_t>(total));

        // ---- array flags: miUINT32(6), 8 bytes -----------------------
        write_u32(6);   // type = miUINT32
        write_u32(8);   // nBytes
        write_u32(6);   // mxDOUBLE_CLASS = 6
        write_u32(0);   // reserved

        // ---- dimensions: miINT32(5), 8 bytes -------------------------
        write_u32(5);   // type = miINT32
        write_u32(8);   // nBytes (2 × int32)
        write_i32(rows);
        write_i32(cols);

        // ---- name: miINT8(1) -----------------------------------------
        write_u32(1);   // type = miINT8
        write_u32(static_cast<uint32_t>(name_bytes));
        file_.write(name.data(), name_bytes);
        write_zeros(name_padded - name_bytes);

        // ---- real data: miDOUBLE(9) -- column-major ------------------
        write_u32(9);   // type = miDOUBLE
        write_u32(static_cast<uint32_t>(data_bytes));
        for (int j = 0; j < cols; ++j)
            for (int i = 0; i < rows; ++i)
                write_f64(data[static_cast<size_t>(i) * cols + j]);
        write_zeros(data_padded - data_bytes);
    }

    // Convenience overload for std::vector<double> (row-major, rows×cols).
    void write_matrix(const std::string&         name,
                      const std::vector<double>& data,
                      int                        rows,
                      int                        cols)
    {
        write_matrix(name, data.data(), rows, cols);
    }

private:
    std::ofstream file_;

    // ---- helpers -------------------------------------------------------
    static int pad8(int n) { return (n + 7) & ~7; }

    void write_u32(uint32_t v) { file_.write(reinterpret_cast<const char*>(&v), 4); }
    void write_i32(int32_t  v) { file_.write(reinterpret_cast<const char*>(&v), 4); }
    void write_f64(double   v) { file_.write(reinterpret_cast<const char*>(&v), 8); }

    void write_zeros(int n) {
        static const char z[8] = {};
        while (n > 0) {
            int chunk = (n < 8) ? n : 8;
            file_.write(z, chunk);
            n -= chunk;
        }
    }

    void write_header() {
        // 128-byte MAT-file v5 header
        char hdr[128];
        std::memset(hdr, ' ', 128);

        // The 116-byte description text must begin with the literal
        // string "MATLAB 5.0 MAT-file" so that MAT-file readers recognise
        // the format. This is part of the MAT-file v5 specification.
        const char* desc = "MATLAB 5.0 MAT-file, Platform: PCWIN64, "
                           "Created by walking_robot_cpp";
        const size_t dlen = std::strlen(desc);
        std::memcpy(hdr, desc, dlen < 116 ? dlen : 116);

        // Bytes 116-123: subsystem data offset (unused, all zero)
        std::memset(hdr + 116, 0, 8);

        // Bytes 124-125: version = 0x0100 (little-endian: 0x00, 0x01)
        hdr[124] = 0x00;
        hdr[125] = 0x01;

        // Bytes 126-127: endian indicator for little-endian = 'I','M'
        hdr[126] = 'I';
        hdr[127] = 'M';

        file_.write(hdr, 128);
    }
};
