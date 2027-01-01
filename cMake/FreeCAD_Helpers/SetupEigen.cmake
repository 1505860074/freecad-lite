macro(SetupEigen)
# -------------------------------- Eigen --------------------------------

    # necessary for Sketcher and Assembly modules

    find_package(Eigen3)
    if(NOT EIGEN3_FOUND)
        message("=================\n"
                "Eigen3 not found.\n"
                "=================\n")
    endif(NOT EIGEN3_FOUND)

endmacro(SetupEigen)
