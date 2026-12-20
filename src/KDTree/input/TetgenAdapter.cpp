/*
 * This file is taken from:
 *   https://https://github.com/esa/polyhedral-gravity-model
 *
 * Original authors: Schuhmacher, J., Blazquez, E., Gratl, F., Izzo, D., & Gómez, P.
 * License: GPL-3.0
 */

#include "TetgenAdapter.h"
#include "KDTree/util/Constants.h"

#include <filesystem>

namespace kdtree {

    TetgenAdapter::TetgenAdapter(std::vector<std::string> fileNames)
        : _tetgenio{},
          _fileNames{std::move(fileNames)},
          _vertices{},
          _faces{} {
    }

    std::tuple<std::vector<Vertex>, const std::vector<IndexVector>> TetgenAdapter::getPolyhedralSource() {
        //1. Step: Read in from files
        for (const auto &fileName: _fileNames) {
            const size_t pos = fileName.find_last_of('.');
            std::string name = fileName.substr(0, pos);
            if (!std::filesystem::exists(fileName)) {
                throw std::runtime_error("TetgenAdapter::getPolyhedralSource(): File " + fileName + " does not exist");
            }
            std::string suffix = fileName.substr(pos + 1);
            _suffixToOperation.at(suffix)(name);
        }

        //2. Convert tetgenio to Polyhedron
        return std::make_tuple(this->_vertices, _faces);
    }

    void TetgenAdapter::readNode(const std::string &filename) {
        this->checkIntegrity(filename, 'v');
        try {
            _tetgenio.load_node(const_cast<char *>(filename.c_str()));
            this->addVertices();
        } catch (...) {
            throw std::runtime_error(constants::TETGEN_DEFAULT_EXCEPTION_MSG);
        }
    }

    void TetgenAdapter::readFace(const std::string &filename) {
        this->checkIntegrity(filename, 'f');
        try {
            _tetgenio.load_face(const_cast<char *>(filename.c_str()));
            this->addFacesByTrifaces();
        } catch (...) {
            std::string message{constants::TETGEN_DEFAULT_EXCEPTION_MSG};
            message.append(" A second possible issue could be a wrong file order, e.g. the .face file was read before "
                           "the .node file. In this case just reverse the parameters in the input file list.");
            throw std::runtime_error(message);
        }
    }

    void TetgenAdapter::readOff(const std::string &filename) {
        this->checkIntegrity(filename, 'a');
        try {
            _tetgenio.load_off(const_cast<char *>(filename.c_str()));
            this->addVerticesAndFacesByTriangulation();
        } catch (...) {
            throw std::runtime_error(constants::TETGEN_DEFAULT_EXCEPTION_MSG);
        }
    }

    void TetgenAdapter::readPly(const std::string &filename) {
        this->checkIntegrity(filename, 'a');
        try {
            _tetgenio.load_ply(const_cast<char *>(filename.c_str()));
            this->addVerticesAndFacesByTriangulation();
        } catch (...) {
            throw std::runtime_error(constants::TETGEN_DEFAULT_EXCEPTION_MSG);
        }
    }

    void TetgenAdapter::readStl(const std::string &filename) {
        this->checkIntegrity(filename, 'a');
        try {
            _tetgenio.load_stl(const_cast<char *>(filename.c_str()));
            this->addVerticesAndFacesByTriangulation();
        } catch (...) {
            throw std::runtime_error(constants::TETGEN_DEFAULT_EXCEPTION_MSG);
        }
    }

    void TetgenAdapter::readMesh(const std::string &filename) {
        this->checkIntegrity(filename, 'a');
        try {
            _tetgenio.load_medit(const_cast<char *>(filename.c_str()), 0);
            this->addVerticesAndFacesByTriangulation();
        } catch (...) {
            throw std::runtime_error(constants::TETGEN_DEFAULT_EXCEPTION_MSG);
        }
    }

    void TetgenAdapter::checkIntegrity(const std::string &filename, const char what) const {
        if ((what == 'v' || what == 'a') && _tetgenio.numberofpoints != 0) {
            throw std::runtime_error(
                    "The Polyhedron already has well defined nodes! The information of " + filename + ".node is redundant!");
        } else if ((what == 'f' || what == 'a') && (_tetgenio.numberoftrifaces != 0 || _tetgenio.numberoffacets != 0)) {
            throw std::runtime_error(
                    "The Polyhedron already has well defined faces! The information of " + filename + ".node is redundant!");
        }
    }

    void TetgenAdapter::addVertices() {
        size_t numberOfPoints = static_cast<size_t>(_tetgenio.numberofpoints);
        _vertices.clear();
        _vertices.reserve(numberOfPoints);
        for (size_t i = 0; i < numberOfPoints * 3; i += 3) {
            _vertices.push_back({_tetgenio.pointlist[i],
                                 _tetgenio.pointlist[i + 1],
                                 _tetgenio.pointlist[i + 2]});
        }
    }

    void TetgenAdapter::addFacesByTrifaces() {
        size_t numberOfFaces = static_cast<size_t>(_tetgenio.numberoftrifaces);
        _faces.clear();
        _faces.reserve(numberOfFaces);
        for (size_t i = 0; i < numberOfFaces * 3; i += 3) {
            _faces.push_back({static_cast<size_t>(_tetgenio.trifacelist[i]),
                              static_cast<size_t>(_tetgenio.trifacelist[i + 1]),
                              static_cast<size_t>(_tetgenio.trifacelist[i + 2])});
        }
    }

    void TetgenAdapter::addVerticesAndFacesByTriangulation() {
        tetgenbehavior tetgenbehavior;
        tetgenbehavior.zeroindex = 1;
        tetrahedralize(&tetgenbehavior, &_tetgenio, &_tetgenio);
        this->addVertices();
        this->addFacesByTrifaces();
    }

}// namespace kdtree
