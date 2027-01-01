"""riscv-arch-test's `act` for a core with RV32E, with the same arguments.

The suite has programs for RV32E, but picks them by the extensions that the
configuration names, and the database that it checks those against, UDB, has no
E: see issue 787 of riscv/riscv-unified-db. So the configuration says I, and this
has E take its place once the database has accepted it.
"""

from act import act, select_tests

implemented = select_tests.get_implemented_extensions


def with_e(path):
    return implemented(path) - {"I"} | {"E"}


if __name__ == "__main__":
    select_tests.get_implemented_extensions = with_e
    act.main()
