#pragma once

#include "PLYFile.h"
#include <cstdint>
#include <filesystem>
#include <istream>
#include <string>
#include <vector>

namespace Phantom {
	namespace PC {

		/// @brief Reads a PLY file and stores the parsed vertex data into a PLYFile object.
		/// Supports ASCII, binary little-endian, and binary big-endian formats.
		/// Vertex x/y/z positions are mandatory; red/green/blue and nx/ny/nz are read as
		/// colors and normals (and radius as a per-point radius) when present (integer color channels are normalized by their
		/// type's maximum, so uchar 0-255 becomes 0-1). Face and other elements are skipped.
		class PLYFileReader
		{
		public:
			/// @brief Reads the specified PLY file.
			/// @param filename Path to the PLY file.
			/// @return true on success, false on failure.
			bool read(const std::filesystem::path& filename);

			/// @brief Returns last error message from read operation.
			const std::string& getLastError() const { return lastError_; }

			/// @brief Returns a const reference to the parsed PLYFile.
			/// @return Const reference to the PLYFile.
			const PLYFile& getFile() const { return file; }

			/// @brief Returns a reference to the parsed PLYFile.
			/// @return Reference to the PLYFile.
			PLYFile& getFile() { return file; }

		private:
			PLYFile file;
          std::string lastError_;
		};

	}
}
