idf_component_register(SRCS "i2c_slave.cpp"
                    INCLUDE_DIRS "include"
                    REQUIRES i2c_master
)
