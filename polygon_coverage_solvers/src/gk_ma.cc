/*
 * polygon_coverage_planning implements algorithms for coverage planning in
 * general polygons with holes. Copyright (C) 2019, Rik Bähnemann, Autonomous
 * Systems Lab, ETH Zürich
 *
 * This program is free software: you can redistribute it and/or modify it under
 * the terms of the GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option) any later
 * version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS
 * FOR A PARTICULAR PURPOSE. See the GNU General Public License for more
 * details.
 *
 * You should have received a copy of the GNU General Public License along with
 * this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "polygon_coverage_solvers/gk_ma.h"

#include <mono/jit/jit.h>
#include <mono/metadata/assembly.h>
#include <mono/metadata/class.h>

/*#include <ros/assert.h>
#include <ros/console.h>*/
#include <rclcpp/rclcpp.hpp>
#include <cassert>
#include <stdexcept>
#include <vector>
#include <set>
//#include <ros/package.h>
#include <ament_index_cpp/get_package_share_directory.hpp>

namespace polygon_coverage_planning {
namespace gk_ma {

const std::string kFile = "GkMa.exe";
const std::string kPackageName = "polygon_coverage_solvers";
const std::string kPackagePath =
    ament_index_cpp::get_package_share_directory(kPackageName);
const std::string kRuntimePath = kPackagePath + "/gk_ma";
const std::string kExecutablePath = kRuntimePath + "/" + kFile;

bool Task::mIsSquare() const {
  for (size_t i = 0; i < m.size(); ++i) {
    if (m[i].size() != m.size()) {
      return false;
    }
  }
  return true;
}

bool Task::mIsSymmetric() const {
  if (!mIsSquare()) {
    return false;
  }
  for (size_t i = 0; i < m.size(); ++i) {
    for (size_t j = 0; j < m[i].size(); ++j) {
      if (m[i][j] != m[j][i]) {
        return false;
      }
    }
  }
  return true;
}

GkMa::GkMa() {
  domain_ = mono_jit_init(kFile.c_str());
  if (!domain_) {
    throw std::runtime_error("Failed to initialize the Mono JIT runtime.");
  }

  MonoAssembly* assembly =
      mono_domain_assembly_open(domain_, kExecutablePath.c_str());

  if (!assembly) {
    const std::string message =
        "Failed to open GkMa assembly: " + kExecutablePath;
    mono_jit_cleanup(domain_);
    domain_ = nullptr;
    throw std::runtime_error(message);
  }

  MonoImage* image = mono_assembly_get_image(assembly);
  if (!image) {
    throw std::runtime_error(
        "Failed to obtain the Mono image from: " + kExecutablePath);
  }

  solver_class_ = mono_class_from_name(image, "GkMa", "OurSolver");
  if (!solver_class_) {
    throw std::runtime_error(
        "Cannot find GkMa.OurSolver in assembly: " + kExecutablePath);
  }

  solver_ = mono_object_new(domain_, solver_class_);
  if (!solver_) {
    throw std::runtime_error("Failed to allocate the GkMa solver object.");
  }
}

GkMa::~GkMa() { mono_jit_cleanup(domain_); }

void GkMa::setSolver(const std::string& file, bool binary) {
  void* args[2];
  args[0] = mono_string_new(domain_, file.c_str());
  args[1] = &binary;

  // Find constructor method.
  void* iter = NULL;
  MonoMethod* ctor = NULL;
  while ((ctor = mono_class_get_methods(solver_class_, &iter))) {
    if (strcmp(mono_method_get_name(ctor), ".ctor") == 0) {
      // Check if the ctor takes two arguments.
      MonoMethodSignature* sig = mono_method_signature(ctor);
      if (mono_signature_get_param_count(sig) == 2) {
        break;
      }
    }
  }

  mono_runtime_invoke(ctor, solver_, args, NULL);
  MonoObject* exception = nullptr;
  mono_runtime_invoke(ctor, solver_, args, &exception);
  if (exception) {
    mono_print_unhandled_exception(exception);
  }
}

void GkMa::setSolver(const Task& task) {
  MonoImage* image = mono_class_get_image(solver_class_);
  if (!image) {
    throw std::runtime_error("Failed to obtain the GkMa assembly image.");
  }

  // The managed API is:
  //   GkMa.Loader.Task(int[][], int[][], Point[], bool)
  //   GkMa.OurSolver(Task)
  MonoClass* task_class =
      mono_class_from_name(image, "GkMa.Loader", "Task");
  if (!task_class) {
    throw std::runtime_error(
        "Cannot find managed class GkMa.Loader.Task.");
  }

  // Select the Task constructor whose first parameter is int[][].
  // Task also has an int[,] overload, so argument count alone is insufficient.
  MonoMethod* task_ctor = nullptr;
  void* task_iter = nullptr;

  while (MonoMethod* method =
             mono_class_get_methods(task_class, &task_iter)) {
    if (strcmp(mono_method_get_name(method), ".ctor") != 0) {
      continue;
    }

    MonoMethodSignature* signature = mono_method_signature(method);
    if (!signature ||
        mono_signature_get_param_count(signature) != 4) {
      continue;
    }

    void* parameter_iter = nullptr;
    MonoType* first_parameter =
        mono_signature_get_params(signature, &parameter_iter);

    if (first_parameter &&
        mono_type_get_type(first_parameter) == MONO_TYPE_SZARRAY) {
      task_ctor = method;
      break;
    }
  }

  if (!task_ctor) {
    throw std::runtime_error(
        "Cannot find GkMa.Loader.Task(int[][], int[][], "
        "Point[], bool).");
  }

  MonoArray* matrix = vectorOfVectorToMonoArray(task.m);
  MonoArray* clusters = vectorOfVectorToMonoArray(task.clusters);

  MonoObject* managed_task = mono_object_new(domain_, task_class);
  if (!managed_task) {
    throw std::runtime_error(
        "Failed to allocate GkMa.Loader.Task.");
  }

  mono_bool is_symmetric = task.mIsSymmetric() ? 1 : 0;

  void* task_args[4];
  task_args[0] = matrix;
  task_args[1] = clusters;

  // GkMa's optimisation uses the cost matrix and cluster membership.
  // Geometric Point values are not required for this solver interface.
  task_args[2] = nullptr;
  task_args[3] = &is_symmetric;

  MonoObject* exception = nullptr;
  mono_runtime_invoke(
      task_ctor, managed_task, task_args, &exception);

  if (exception) {
    mono_print_unhandled_exception(exception);
    throw std::runtime_error(
        "Managed GkMa.Loader.Task constructor failed.");
  }

  // Find OurSolver(Task).
  MonoMethod* solver_ctor = nullptr;
  void* solver_iter = nullptr;

  while (MonoMethod* method =
             mono_class_get_methods(solver_class_, &solver_iter)) {
    if (strcmp(mono_method_get_name(method), ".ctor") != 0) {
      continue;
    }

    MonoMethodSignature* signature = mono_method_signature(method);
    if (signature &&
        mono_signature_get_param_count(signature) == 1) {
      solver_ctor = method;
      break;
    }
  }

  if (!solver_ctor) {
    throw std::runtime_error(
        "Cannot find GkMa.OurSolver(GkMa.Loader.Task).");
  }

  // Allocate a fresh solver for each task.
  solver_ = mono_object_new(domain_, solver_class_);
  if (!solver_) {
    throw std::runtime_error(
        "Failed to allocate GkMa.OurSolver.");
  }

  void* solver_args[1];
  solver_args[0] = managed_task;

  exception = nullptr;
  mono_runtime_invoke(
      solver_ctor, solver_, solver_args, &exception);

  if (exception) {
    mono_print_unhandled_exception(exception);
    throw std::runtime_error(
        "Managed GkMa.OurSolver constructor failed.");
  }
}

MonoArray* GkMa::vectorOfVectorToMonoArray(
    const std::vector<std::vector<int>>& in) const {
  // The element type of int[][] is int[], not System.Array.
  MonoClass* int_array_class =
      mono_array_class_get(mono_get_int32_class(), 1);

  if (!int_array_class) {
    throw std::runtime_error(
        "Failed to obtain the managed int[] class.");
  }

  MonoArray* result =
      mono_array_new(domain_, int_array_class, in.size());

  if (!result) {
    throw std::runtime_error(
        "Failed to allocate managed int[][] array.");
  }

  for (size_t i = 0; i < in.size(); ++i) {
    MonoArray* row =
        mono_array_new(
            domain_, mono_get_int32_class(), in[i].size());

    if (!row) {
      throw std::runtime_error(
          "Failed to allocate a managed int[] row.");
    }

    for (size_t j = 0; j < in[i].size(); ++j) {
      mono_array_set(row, int, j, in[i][j]);
    }

    mono_array_setref(result, i, row);
  }

  return result;
}

bool GkMa::solve() {
  // TODO(rikba): Check if solver ctor was called.
  /*if (!solver_) {
    ROS_ERROR_STREAM("Solver not set.");
    return false;
    }*/
  if (!solver_) {
    RCLCPP_ERROR(rclcpp::get_logger("gkma_solve"), "Solver not set.");
    return false;
    }


  // Find methods SolutionAtIndex(int index) and Solve().
  void* iter = NULL;
  MonoMethod* m = NULL;
  MonoMethod* solve = NULL;
  MonoMethod* solution_at_index = NULL;
  while ((m = mono_class_get_methods(solver_class_, &iter))) {
    if (strcmp(mono_method_get_name(m), "Solve") == 0) {
      solve = m;
    } else if (strcmp(mono_method_get_name(m), "SolutionAtIndex") == 0) {
      solution_at_index = m;
    }
  }
  if (solve == NULL || solution_at_index == NULL) {
    /*ROS_ERROR_COND(solve == NULL, "Method Solve() not found.");
    ROS_ERROR_COND(solution_at_index == NULL,
                   "Method SolutionAtIndex(int index) not found.");*/
    RCLCPP_ERROR(rclcpp::get_logger("gkma_solve"), "Method Solve() not found.");
    RCLCPP_ERROR(rclcpp::get_logger("gkma_solve"), "Method SolutionAtIndex(int index) not found.");
    return false;
  }

  // Solve()
  mono_runtime_invoke(solve, solver_, NULL, NULL);

  // Solution().
  MonoProperty* prop =
      mono_class_get_property_from_name(solver_class_, "SolutionLength");
  MonoMethod* solution_length = mono_property_get_get_method(prop);
  if (solution_length == NULL) {
    //ROS_ERROR_STREAM("Getter SolutionLength() not found.");
    RCLCPP_ERROR(rclcpp::get_logger("gkma_solve"),"Getter SolutionLength() not found.");
    return false;
  }
  MonoObject* result =
      mono_runtime_invoke(solution_length, solver_, NULL, NULL);
  int num_nodes = *(int*)mono_object_unbox(result);

  solution_.resize(num_nodes);
  for (int i = 0; i < num_nodes; ++i) {
    void* args[1];
    args[0] = &i;
    MonoObject* node =
        mono_runtime_invoke(solution_at_index, solver_, args, NULL);
    solution_[i] = *(int*)mono_object_unbox(node);
  }

  return true;
}

}  // namespace gk_ma
}  // namespace polygon_coverage_planning
