from setuptools import setup, find_packages

setup(
    name="alpha1s-sdk",
    version="0.1.0",
    description="Reverse-engineered Python SDK for UBTECH Alpha 1S robot (BT protocol)",
    author="Supernova Labs",
    author_email="adam@supernovalabs.co.uk",
    url="https://github.com/supernovalabs/alpha1s-ros",
    packages=find_packages(),
    python_requires=">=3.8",
    install_requires=[],  # pybluez2 or bleak are optional runtime deps
    extras_require={
        "rfcomm": ["pybluez2"],
        "ble": ["bleak>=0.20"],
        "all": ["pybluez2", "bleak>=0.20"],
    },
    classifiers=[
        "Development Status :: 3 - Alpha",
        "Intended Audience :: Developers",
        "Topic :: Scientific/Engineering :: Robotics",
        "License :: OSI Approved :: MIT License",
        "Programming Language :: Python :: 3",
    ],
)
