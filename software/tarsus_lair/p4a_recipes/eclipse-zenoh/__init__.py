"""Zenoh's Python package for Android. It is written in Rust and PyPI has no Android version, so it is compiled here."""
from glob import glob
from os.path import join
import sh
from pythonforandroid.logger import shprint
from pythonforandroid.recipe import Recipe, RustCompiledComponentsRecipe
from pythonforandroid.util import current_directory


class EclipseZenohRecipe(RustCompiledComponentsRecipe):
    version = '1.10.2'
    url = 'https://files.pythonhosted.org/packages/source/e/eclipse-zenoh/eclipse_zenoh-{version}.tar.gz'
    sha256sum = 'a338f4d1a0a736cbae4e1f5becdd2e81a6a2e5934ffa8a4b1436cf0fbac7fb2e'
    site_packages_name = 'zenoh'
    # everything except shared memory, which does not compile for Android
    extra_build_args = ['--config-setting', 'build-args=--no-default-features --features=zenoh-ext,zenoh/default']

    def get_recipe_env(self, arch, **kwargs):
        env = super().get_recipe_env(arch, **kwargs)
        # Zenoh names its own Rust version in rust-toolchain.toml, and that one needs the Android target too
        with current_directory(self.get_build_dir(arch.arch)): shprint(sh.rustup, 'target', 'add', self.RUST_ARCH_CODES[arch.arch])
        return env

    def install_wheel(self, arch, built_wheels):
        super().install_wheel(arch, built_wheels)
        # PyO3 also links libpython3.so, which Android's Python does not have. Everything it needs is in libpython3.x.so.
        patchelf = sh.Command(join(Recipe.get_recipe('hostpython3', self.ctx).local_bin, 'patchelf'))
        libraries = glob(join(self.ctx.get_python_install_dir(arch.arch), 'zenoh', '*.so'))
        assert libraries, 'the Zenoh library is missing'
        for library in libraries: shprint(patchelf, '--remove-needed', 'libpython3.so', library)


recipe = EclipseZenohRecipe()
