"""Zenoh's Python package for Android. It is written in Rust and PyPI has no Android version, so it is compiled here."""
from pythonforandroid.recipe import RustCompiledComponentsRecipe


class EclipseZenohRecipe(RustCompiledComponentsRecipe):
    version = '1.10.2'
    url = 'https://files.pythonhosted.org/packages/source/e/eclipse-zenoh/eclipse_zenoh-{version}.tar.gz'
    sha256sum = 'a338f4d1a0a736cbae4e1f5becdd2e81a6a2e5934ffa8a4b1436cf0fbac7fb2e'
    site_packages_name = 'zenoh'


recipe = EclipseZenohRecipe()
